// Song Sync: starts the level song at the same exact moment on every attempt.
//
// Why it's needed (GD 2.2081): the game mixes audio in blocks of 512 samples (11.6 ms) and an
// unpaused song can only start on a block boundary. Respawns land at a random point inside a
// block, so the song starts 0 to 11.6 ms after the level does, differently each attempt.
//
// The fix, in the order the game runs it on a respawn:
//   1. PlayLayer::resetLevel pauses the music and seeks the song (setMusicTimeMS).
//      -> we seek that much further into the song (songSkip).
//   2. Two frames later GJBaseGameLayer::update calls resumeAudio and the level starts moving.
//      -> just before that, we tell FMOD the exact sample at which the music group may start:
//         kLead after the level's time zero.
// The two shifts cancel out on average, so the sync you're used to stays the same and only the
// randomness goes away. Physics, inputs and frame times are never touched.

#include <Geode/Geode.hpp>
#include <Geode/modify/CCScheduler.hpp>
#include <Geode/modify/FMODAudioEngine.hpp>
#include <Geode/modify/GJBaseGameLayer.hpp>
#include <Geode/modify/PlayLayer.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#if GEODE_COMP_GD_VERSION >= 22091
#include <asp/fs/File.hpp>
#include <asp/fs/fs.hpp>
using GDString = std::string;
#else
#include <filesystem>
#include <fstream>
using GDString = gd::string;
#endif

using namespace geode::prelude;

#ifdef SONGSYNC_AUTOTEST
#define TRACE(...) log::info(__VA_ARGS__)
#else
#define TRACE(...) (void)0
#endif

namespace {

// The normal mod fixes every attempt and measures nothing. Compare builds (-DSONGSYNC_COMPARE=ON) fix
// every other attempt and log the timing of both kinds. The self-test measures too.
#ifdef SONGSYNC_COMPARE
constexpr bool kCompare = true;
#else
constexpr bool kCompare = false;
#endif
#if defined(SONGSYNC_COMPARE) || defined(SONGSYNC_AUTOTEST)
constexpr bool kMeasure = true;
#else
constexpr bool kMeasure = false;
#endif

constexpr double kLead = 0.034;        // the song starts this long after the level's time zero
constexpr double kMinLead = 0.004;     // but never sooner than this from now
constexpr double kSeekLead = 0.016;
constexpr double kTriggerExpire = 2.0;
constexpr double kStall = 0.015;       // a clock this far outside its usual range means the audio stalled
constexpr double kMeasureFor = 0.30;   // seconds of an attempt used for the measurement
constexpr double kMeasureMin = 0.12;   // shortest attempt that still gives a usable one

double now() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

double median(std::vector<double>& v) {
    auto mid = v.begin() + v.size() / 2;
    std::nth_element(v.begin(), mid, v.end());
    return *mid;
}

struct DspLock {
    FMOD::System* system = nullptr;
    explicit DspLock(FMOD::System* sys) : system(sys) {
        if (system) system->lockDSP();
    }
    ~DspLock() {
        if (system) system->unlockDSP();
    }
    DspLock(DspLock const&) = delete;
    DspLock& operator=(DspLock const&) = delete;
};

double s_frameLength = 1.0 / 240;  // usual length of a frame: median of the recent ones
std::array<double, 240> s_frameLengths{};
size_t s_frameIndex = 0;

// Follows FMOD's output sample counter, so any moment can be turned into a sample number.
//
// Samples reach the speakers at a perfectly even rate (checked with a recording of what Windows
// plays: within 0.1 ms over 70 s). But the counter only shows when samples were mixed, and mixing
// is uneven: it jumps a block at a time, and it runs about 0.05% fast until it is some 10 ms ahead,
// then waits, in a cycle of about 20 s. So: the median of each second hides the jumps, and the
// middle of the range those medians cover over 70 s hides the cycle.
struct AudioClock {
    struct Reading { double t; double value; };
    std::deque<Reading> second;   // the last second of raw readings (value = counter)
    std::deque<Reading> levels;   // medians of (counter - rate * time), two per second, 70 s of them
    double nextLevel = 0;
    double rate = 44100;
    double block = 512;

    static FMOD::ChannelGroup* master() {
        auto engine = FMODAudioEngine::sharedEngine();
        FMOD::ChannelGroup* group = nullptr;
        if (engine && engine->m_system) engine->m_system->getMasterChannelGroup(&group);
        return group;
    }

    static double samplesNow() {
        unsigned long long c = 0;
        if (auto group = master()) group->getDSPClock(&c, nullptr);
        return static_cast<double>(c);
    }

    void refreshFormat() {
        auto engine = FMODAudioEngine::sharedEngine();
        if (!engine || !engine->m_system) return;
        int r = 0, count = 0;
        unsigned int b = 0;
        double const before = rate;
        if (engine->m_system->getSoftwareFormat(&r, nullptr, nullptr) == FMOD_OK && r > 0) rate = r;
        if (engine->m_system->getDSPBufferSize(&b, &count) == FMOD_OK && b > 0) block = b;
        if (rate != before) { second.clear(); levels.clear(); }
    }

    std::pair<double, double> range() const {
        auto [lo, hi] = std::ranges::minmax_element(levels, {}, &Reading::value);
        return {lo->value, hi->value};
    }

    void poll(double t) {
        double const c = samplesNow();
        if (c <= 0) return;
        if (!second.empty()) {
            if (c == second.back().value) return;
            if (c < second.back().value) { second.clear(); levels.clear(); }   // audio engine restarted
        }
        second.push_back({t, c});
        while (t - second.front().t > 1.0) second.pop_front();
        if (nextLevel == 0) { refreshFormat(); nextLevel = t + 1.0; }
        if (t < nextLevel || second.size() < 20) return;
        nextLevel = t + 0.5;

        std::vector<double> v;
        for (auto const& r : second) v.push_back(r.value - rate * r.t);
        double const level = median(v);
        if (!levels.empty()) {
            auto const [lo, hi] = range();
            if (level < lo - kStall * rate || level > hi + kStall * rate) levels.clear();
        }
        levels.push_back({t, level});
        while (t - levels.front().t > 70) levels.pop_front();
    }

    // Sample number that corresponds to time zero of now(); add rate * t for any other moment.
    std::optional<double> origin() const {
        if (levels.empty()) return std::nullopt;
        auto const [lo, hi] = range();
        // A change of the counter is noticed half a frame late on average, so take that back out.
        return (lo + hi) / 2 + rate * std::min(s_frameLength, block / rate) / 2;
    }

    // How much of the cycle has been seen, in ms. Around 10 once the clock has settled.
    double rangeMs() const {
        if (levels.empty()) return 0;
        auto const [lo, hi] = range();
        return (hi - lo) / rate * 1000;
    }
};

struct Attempt {
    bool active = false;
    bool fixed = false;
    double advance = 0;       // seconds the song was seeked ahead
    double target = 0;        // scheduled start sample (fixed attempts)
    double levelStart = 0;    // level time before the first moving frame
    double resumedAt = 0;
    double firstDelta = 0;
    double startSample = 0;   // earliest estimate of the output sample the song began on
    unsigned int position = 0;  // song position in samples while still paused
    double songRate = 44100;
    FMOD::Channel* channel = nullptr;
    std::vector<double> levelZero;
};

AudioClock s_clock;
Attempt s_attempt;
double s_frameStart = 0;
double s_realDelta = 0;         // unscaled dt passed to CCScheduler::update
double s_delta = 0;             // scaled dt passed to GJBaseGameLayer::update
double s_levelTimeBefore = 0;
double s_extraDeltaBefore = 0;
double s_lastUpdateTime = 0;    // wall clock of the last frame that stepped physics
bool s_inUpdate = false;
int s_insideReset = 0;
bool s_inPauseGame = false;
double s_prePauseGroupPitch = 1.0;
bool s_seeked = false;          // the song was seeked for the coming attempt
bool s_awaitingResume = false;
bool s_resetResumed = false;
double s_resetLevelZero = 0;
bool s_fixNext = false;
double s_advance = 0;
double s_seekWait = 0;          // seconds the game was frozen while the song seeked
int s_musicID = 0;
unsigned int s_count = 0;
std::string s_rows;             // log lines waiting to be written
std::string s_triggerRows;
std::string s_pauseRows;

struct ChannelTrack {
    FMOD::Channel* channel = nullptr;
    double songRate = 44100;
    unsigned int lastPcm = 0;
    double masterAtPcmZero = 0;
    bool looping = false;
    unsigned int loopStart = 0;
    unsigned int loopEnd = 0;
    int settleSamples = 0;
    bool settled = false;
    bool valid = false;
};

struct PausedChannel {
    int musicID = 0;
    FMOD::Channel* channel = nullptr;
    double songRate = 44100;
    double groupPitch = 1.0;
    double exactPcmAtFreeze = 0;
    unsigned int pcmAtPause = 0;
    bool looping = false;
    unsigned int loopStart = 0;
    unsigned int loopEnd = 0;
    unsigned int lengthPcm = 0;
    bool hasStop = false;
    bool stopChannels = true;
    double remStopSec = 0;
    std::vector<std::pair<double, float>> fadePointsSec;
    bool seekIssued = false;
    bool seekSkipped = false;
    bool pastEnd = false;
    double desiredPcmUnwrapped = 0;
};

struct PendingTrigger {
    double due = 0;
    double plannedStart = 0;
    double pausedOffset = 0;
    int skipSongMs = 0;
    float pitch = 1.f;
    bool fromReset = false;
    bool prep = false;
    bool seeked = false;
    bool retriedSeek = false;
    bool parkedForReset = false;
    bool paused = false;
    bool fixed = true;
};

struct ActivatingTrigger {
    bool active = false;
    double due = 0;
    bool fromReset = false;
};

struct StartingTrigger {
    bool active = false;
    int channelID = 0;
    double due = 0;
    double startTime = 0;
    int skipSongMs = 0;
    float pitch = 1.f;
    bool fixed = false;
};

struct TriggerMeasure {
    bool active = false;
    bool fixed = false;
    bool isPause = false;
    int channelID = 0;
    double due = 0;
    double advanceReal = 0;
    double target = 0;
    double resumedAt = 0;
    double startSample = 0;
    unsigned int position = 0;
    double songRate = 44100;
    FMOD::Channel* channel = nullptr;
};

// Track queue 1 (preparing) and queue 2 (prepped / parked) separately so a new Prep on the same
// channel cannot overwrite an already-prepped entry waiting for Load Prep.
std::unordered_map<int, PendingTrigger> s_pending;
std::unordered_map<int, PendingTrigger> s_pendingReady;
std::unordered_map<int, ChannelTrack> s_tracks;
std::vector<PausedChannel> s_pausedChannels;
bool s_pausedStateValid = false;
bool s_pausedFixed = false;
ActivatingTrigger s_activating;
StartingTrigger s_startingTrigger;
std::vector<TriggerMeasure> s_triggerMeasures;

double groupPitch(FMODAudioEngine* engine) {
    float p = 1.f;
    if (engine && engine->m_backgroundMusicChannel &&
        engine->m_backgroundMusicChannel->getPitch(&p) == FMOD_OK && p > 0.f) {
        return static_cast<double>(p);
    }
    return 1.0;
}

double effectiveChannelRate(FMOD::Channel* channel, double grpPitch) {
    if (!channel) return 44100.0;
    float freq = 0.f;
    float chPitch = 1.f;
    if (channel->getFrequency(&freq) != FMOD_OK || freq <= 0.f) freq = 44100.f;
    if (channel->getPitch(&chPitch) != FMOD_OK || chPitch <= 0.f) chPitch = 1.f;
    double const gp = grpPitch > 0.0 ? grpPitch : 1.0;
    return static_cast<double>(freq) * static_cast<double>(chPitch) * gp;
}

double effectiveChannelRate(FMOD::Channel* channel, FMOD::ChannelGroup* group) {
    float gp = 1.f;
    if (!group || group->getPitch(&gp) != FMOD_OK || gp <= 0.f) gp = 1.f;
    return effectiveChannelRate(channel, static_cast<double>(gp));
}

// GD opens every music stream with FMOD_LOOP_NORMAL and disables looping via setLoopCount(0).
bool readChannelLoop(FMOD::Channel* channel, unsigned int& loopStart, unsigned int& loopEnd) {
    loopStart = 0;
    loopEnd = 0;
    if (!channel) return false;
    FMOD_MODE mode = 0;
    int loopCount = 0;
    if (channel->getMode(&mode) != FMOD_OK || !(mode & FMOD_LOOP_NORMAL)) return false;
    if (channel->getLoopCount(&loopCount) != FMOD_OK || loopCount == 0) return false;
    if (channel->getLoopPoints(&loopStart, FMOD_TIMEUNIT_PCM, &loopEnd, FMOD_TIMEUNIT_PCM) != FMOD_OK) return false;
    return loopEnd > loopStart;
}

void seedTrack(int musicID, FMOD::Channel* channel, double targetMaster, unsigned int initialPcm, double songRate) {
    if (!channel || songRate <= 0.0 || targetMaster <= 0.0) return;
    ChannelTrack tr;
    tr.channel = channel;
    tr.songRate = songRate;
    tr.lastPcm = initialPcm;
    tr.masterAtPcmZero = targetMaster - static_cast<double>(initialPcm) * (s_clock.rate / songRate);
    tr.looping = readChannelLoop(channel, tr.loopStart, tr.loopEnd);
    tr.settled = true;
    tr.valid = true;
    s_tracks[musicID] = tr;
}

bool isSoundReady(FMOD::Sound* sound) {
    if (!sound) return false;
    FMOD_OPENSTATE state = FMOD_OPENSTATE_ERROR;
    if (sound->getOpenState(&state, nullptr, nullptr, nullptr) != FMOD_OK) return false;
    return state == FMOD_OPENSTATE_READY || state == FMOD_OPENSTATE_PLAYING;
}

void waitSoundReady(FMOD::Channel* channel, double maxWaitSec = 0.025) {
    if (!channel) return;
    FMOD::Sound* sound = nullptr;
    if (channel->getCurrentSound(&sound) != FMOD_OK || !sound) return;
    double const deadline = now() + maxWaitSec;
    for (;;) {
        FMOD_OPENSTATE state = FMOD_OPENSTATE_ERROR;
        if (sound->getOpenState(&state, nullptr, nullptr, nullptr) != FMOD_OK) break;
        if (state == FMOD_OPENSTATE_READY || state == FMOD_OPENSTATE_ERROR || state == FMOD_OPENSTATE_PLAYING) break;
        if (now() >= deadline) break;
        std::this_thread::sleep_for(std::chrono::microseconds(250));
    }
}

// Wait for all pending pause-resume seeks together under one shared deadline so multi-channel
// seeks decode in parallel without stacking per-channel waits.
void waitPausedSeeksReady(std::vector<PausedChannel> const& channels, double maxWaitSec) {
    double const deadline = now() + maxWaitSec;
    for (;;) {
        bool anyPending = false;
        for (auto const& sc : channels) {
            if (!sc.channel || !sc.seekIssued || sc.seekSkipped || sc.pastEnd) continue;
            FMOD::Sound* sound = nullptr;
            if (sc.channel->getCurrentSound(&sound) != FMOD_OK || !sound) continue;
            FMOD_OPENSTATE state = FMOD_OPENSTATE_ERROR;
            if (sound->getOpenState(&state, nullptr, nullptr, nullptr) != FMOD_OK) continue;
            if (state != FMOD_OPENSTATE_READY && state != FMOD_OPENSTATE_ERROR && state != FMOD_OPENSTATE_PLAYING) {
                anyPending = true;
                break;
            }
        }
        if (!anyPending || now() >= deadline) break;
        std::this_thread::sleep_for(std::chrono::microseconds(250));
    }
}

bool issuePauseSeek(PausedChannel& sc, double leadSec) {
    if (!sc.channel || sc.songRate <= 0.0) return false;
    double const desired = sc.exactPcmAtFreeze + leadSec * sc.songRate;
    if (desired <= static_cast<double>(sc.pcmAtPause)) {
        sc.desiredPcmUnwrapped = static_cast<double>(sc.pcmAtPause);
        sc.seekIssued = true;
        sc.seekSkipped = true;
        return true;
    }
    if (!sc.looping && sc.lengthPcm > 0 && desired >= static_cast<double>(sc.lengthPcm)) {
        sc.pastEnd = true;
        sc.seekIssued = true;
        sc.seekSkipped = true;
        return true;
    }
    double seekTarget = desired;
    if (sc.looping && seekTarget >= static_cast<double>(sc.loopEnd)) {
        double const loopLen = static_cast<double>(sc.loopEnd - sc.loopStart);
        seekTarget = static_cast<double>(sc.loopStart) + std::fmod(seekTarget - static_cast<double>(sc.loopStart), loopLen);
    }
    unsigned int const posPcm = static_cast<unsigned int>(std::llround(std::max(0.0, seekTarget)));
    if (sc.channel->setPosition(posPcm, FMOD_TIMEUNIT_PCM) != FMOD_OK) return false;
    sc.desiredPcmUnwrapped = desired;
    sc.seekIssued = true;
    sc.seekSkipped = false;
    return true;
}

double unwrapPausedPcm(PausedChannel const& sc, unsigned int actualPcm) {
    double actualUnwrapped = static_cast<double>(actualPcm);
    if (sc.looping) {
        double const loopLen = static_cast<double>(sc.loopEnd - sc.loopStart);
        if (loopLen > 0.0) {
            double const wraps = std::round((sc.desiredPcmUnwrapped - actualUnwrapped) / loopLen);
            actualUnwrapped += wraps * loopLen;
        }
    }
    return actualUnwrapped;
}

void restoreFadePoints(PausedChannel const& sc, unsigned long long chStartParent, double advanceSec, double parentRate) {
    if (sc.fadePointsSec.empty() || !sc.channel) return;
    auto pts = sc.fadePointsSec;
    std::sort(pts.begin(), pts.end(), [](auto const& a, auto const& b) { return a.first < b.first; });
    sc.channel->removeFadePoints(0, std::numeric_limits<unsigned long long>::max());

    bool addedStart = false;
    for (size_t i = 0; i < pts.size(); ++i) {
        double const t = pts[i].first;
        float const v = pts[i].second;
        if (t > advanceSec) {
            if (!addedStart && i > 0) {
                double const t0 = pts[i - 1].first;
                float const v0 = pts[i - 1].second;
                double const span = t - t0;
                float const interp = span > 1e-9
                    ? static_cast<float>(v0 + (v - v0) * std::clamp((advanceSec - t0) / span, 0.0, 1.0))
                    : v0;
                sc.channel->addFadePoint(chStartParent, interp);
                addedStart = true;
            }
            unsigned long long const ptClock = chStartParent +
                static_cast<unsigned long long>(std::llround((t - advanceSec) * parentRate));
            sc.channel->addFadePoint(ptClock, v);
        }
    }
    if (!addedStart && pts.back().first <= advanceSec) {
        sc.channel->addFadePoint(chStartParent, pts.back().second);
    }
}

void clearPauseState() {
    s_pausedChannels.clear();
    s_pausedStateValid = false;
    s_pausedFixed = false;
}

double syncBias() {
    return s_clock.block / s_clock.rate / 2 - 1.0 / 240;
}

double effectivePitch(float channelPitch, FMODAudioEngine* engine) {
    double const cp = channelPitch > 0.f ? static_cast<double>(channelPitch) : 1.0;
    return cp * groupPitch(engine);
}

int computeSkipMs(double leadReal, double pitch, bool ceilRound = false) {
    double const p = pitch > 0.0 ? pitch : 1.0;
    double const ms = std::max(0.0, (leadReal + syncBias()) * p) * 1000.0;
    return static_cast<int>(ceilRound ? std::ceil(ms) : std::lround(ms));
}

double exactStartForSkip(double due, double skipSongMs, double pitch) {
    double const p = pitch > 0.0 ? pitch : 1.0;
    return due + (skipSongMs / 1000.0) / p - syncBias();
}

#if GEODE_COMP_GD_VERSION >= 22091
void appendCsv(char const* filename, char const* header, std::string& rows) {
    if (rows.empty()) return;
    auto const path = Mod::get()->getConfigDir() / filename;
    bool const isNew = !asp::fs::exists(path);
    asp::fs::OpenOptions opts{};
    opts.read = false;
    opts.write = true;
    opts.append = true;
    opts.create = true;
    auto file = asp::fs::File::open(path, opts);
    if (!file) return;
    auto& f = file.unwrap();
    if (isNew && !f.writeAll(header)) return;
    if (f.writeAll(rows)) rows.clear();
}
#else
void appendCsv(char const* filename, char const* header, std::string& rows) {
    if (rows.empty()) return;
    auto const path = Mod::get()->getConfigDir() / filename;
    std::error_code ec;
    bool const isNew = !std::filesystem::exists(path, ec);
    std::ofstream f(path, std::ios::app | std::ios::binary);
    if (f) {
        if (isNew) f << header;
        f << rows;
        rows.clear();
    }
}
#endif

// Only called when leaving or pausing a level, so the disk is never touched during an attempt.
void writeLog() {
    appendCsv(
        "song-sync-log.csv",
        "time,level_id,attempt,level_start_s,fixed,song_late_ms,start_minus_target_samples,rewind_wait_ms,first_frame_ms,block,clock_range_ms\n",
        s_rows);
    appendCsv(
        "song-sync-triggers.csv",
        "time,level_id,attempt,channel_id,fixed,song_late_ms,start_minus_target_samples,skip_ms,block,clock_range_ms\n",
        s_triggerRows);
    appendCsv(
        "song-sync-pauses.csv",
        "time,level_id,attempt,channel_id,fixed,song_late_ms,start_minus_target_samples,skip_ms,block,clock_range_ms\n",
        s_pauseRows);
}

// song_late_ms in song-sync-pauses.csv measures drift added by the pause (ideal = 0.0 ms),
// whereas respawns/triggers target -syncBias() to preserve GD's average offset.
void beginPauseMeasure(FMOD::Channel* channel, int channelID, bool fixed, double resumeZero, double advanceReal, double targetMaster, unsigned int startPcm, double songRate) {
    if (!channel || resumeZero <= 0.0 || songRate <= 0.0) return;
    TriggerMeasure m;
    m.active = true;
    m.fixed = fixed;
    m.isPause = true;
    m.channelID = channelID;
    m.due = resumeZero;
    m.advanceReal = advanceReal;
    m.target = targetMaster;
    m.resumedAt = now();
    m.position = startPcm;
    m.songRate = songRate;
    m.channel = channel;
    s_triggerMeasures.push_back(m);
}

void beginTriggerMeasure(FMODAudioEngine* engine, FMOD::Channel* channel, int channelID, StartingTrigger const& st, double effectiveSkipMs, double targetMaster, unsigned int startPcm, double effPitch) {
    if (!channel || st.due <= 0) return;
    TriggerMeasure m;
    m.active = true;
    m.fixed = st.fixed;
    m.channelID = channelID;
    m.due = st.due;
    double const p = effPitch > 0.0 ? effPitch : 1.0;
    m.advanceReal = st.fixed ? (effectiveSkipMs / 1000.0) / p : 0.0;
    m.target = targetMaster;
    m.resumedAt = now();
    m.channel = channel;
    m.position = startPcm;
    m.songRate = effectiveChannelRate(channel, engine ? engine->m_backgroundMusicChannel : nullptr);
    s_triggerMeasures.push_back(m);
}

void finishTriggerMeasure(TriggerMeasure& m, PlayLayer* layer) {
    if (!m.active) return;
    m.active = false;
    if (!layer || m.startSample <= 0) return;
    if (now() - m.resumedAt < kMeasureMin) return;
    auto origin = s_clock.origin();
    if (!origin) return;
    double const songZero = (m.startSample - *origin) / s_clock.rate;
    double const late = songZero - m.advanceReal - m.due;
    TRACE("{},{},{},{:.4f},{:.1f},{:.1f}", m.isPause ? "pause_truth" : "trigger_truth", m.channelID, m.fixed ? 1 : 0, late * 1000,
        m.fixed ? (m.startSample - m.target) : 0.0, m.advanceReal * 1000);
    auto& dst = m.isPause ? s_pauseRows : s_triggerRows;
    dst += fmt::format("{},{},{},{},{},{:.2f},{},{:.1f},{},{:.1f}\n",
        std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now().time_since_epoch()).count(),
        layer->m_level ? layer->m_level->m_levelID.value() : 0, layer->m_attempts, m.channelID,
        m.fixed ? 1 : 0, late * 1000, m.fixed ? fmt::format("{:.0f}", m.startSample - m.target) : "",
        m.advanceReal * 1000, static_cast<int>(s_clock.block), s_clock.rangeMs());
}

void flushPausedTriggers(FMODAudioEngine* engine, double resumeZero) {
    auto unpauseMap = [&](std::unordered_map<int, PendingTrigger>& map) {
        for (auto& [id, p] : map) {
            if (!p.paused) continue;
            p.paused = false;
            p.due = resumeZero - p.pausedOffset;
            if (p.seeked) {
                p.plannedStart = exactStartForSkip(p.due, p.skipSongMs, effectivePitch(p.pitch, engine));
            }
        }
    };
    unpauseMap(s_pending);
    unpauseMap(s_pendingReady);
}

void flushResetTriggers(FMODAudioEngine* engine) {
    if (!engine) return;
    for (auto& [id, p] : s_pending) {
        if (!p.fromReset || p.prep) continue;
        p.due = s_resetLevelZero;
        if (p.seeked) p.plannedStart = exactStartForSkip(s_resetLevelZero, p.skipSongMs, effectivePitch(p.pitch, engine));
    }
    std::vector<FMODQueuedMusic> ready;
    for (auto& [id, p] : s_pendingReady) {
        if (!p.fromReset || p.prep) continue;
        p.due = s_resetLevelZero;
        if (p.seeked) p.plannedStart = exactStartForSkip(s_resetLevelZero, p.skipSongMs, effectivePitch(p.pitch, engine));
        if (p.parkedForReset) {
            auto it = engine->m_audioState.m_queuedMusicForChannels2.find(id);
            if (it != engine->m_audioState.m_queuedMusicForChannels2.end()) {
                ready.push_back(it->second);
                engine->m_audioState.m_queuedMusicForChannels2.erase(it);
            }
        }
    }
    for (auto& q : ready) engine->triggerQueuedMusic(q);
}

void finishTriggerMeasures(PlayLayer* layer) {
    for (auto& m : s_triggerMeasures) finishTriggerMeasure(m, layer);
    s_triggerMeasures.clear();
}

void finishAttempt(PlayLayer* layer) {
    auto& a = s_attempt;
    if (!a.active) return;
    a.active = false;
    TRACE("finish: {} frames, start {:.0f}, after {:.3f} s", a.levelZero.size(), a.startSample, now() - a.resumedAt);
    if (!layer || a.startSample <= 0 || a.levelZero.size() < 10) return;
    if (now() - a.resumedAt < kMeasureMin) return;
    auto origin = s_clock.origin();
    if (!origin) return;
    double const songZero = (a.startSample - *origin) / s_clock.rate;
    double const late = songZero - a.advance - median(a.levelZero);
    TRACE("truth,{},{:.3f},{:.7f},{:.7f},{:.0f},{:.3f},{:.4f}", a.fixed ? 1 : 0, a.levelStart, median(a.levelZero),
        a.resumedAt, a.startSample, a.advance, late * 1000);
    s_rows += fmt::format("{},{},{},{:.3f},{},{:.2f},{},{:.1f},{:.2f},{},{:.1f}\n",
        std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now().time_since_epoch()).count(),
        layer->m_level ? layer->m_level->m_levelID.value() : 0, layer->m_attempts, a.levelStart,
        a.fixed ? 1 : 0, late * 1000, a.fixed ? fmt::format("{:.0f}", a.startSample - a.target) : "",
        s_seekWait * 1000, a.firstDelta * 1000, static_cast<int>(s_clock.block), s_clock.rangeMs());
}

// How far to skip into the song so a start kLead after time zero keeps the sync you're used to.
// Normal GD unpauses the song one frame after the level's time zero, and FMOD's counter is by then
// half a block ahead on average, so the song normally counts as starting at frame - block/2.
// A fixed 240 fps frame is used here on purpose: the result must not change with the frame rate.
// Whole milliseconds, because that is what the seek takes.
double songSkip() {
    double const seconds = kLead + syncBias();
    return std::max(0.0, std::round(seconds * 1000) / 1000);
}

// Seeks made while an attempt is being set up are the only ones that get shifted.
struct ResetScope {
    ResetScope() {
        if (s_insideReset++ == 0) {
            auto layer = PlayLayer::get();
            finishAttempt(layer);
            finishTriggerMeasures(layer);
            s_pending.clear();
            s_pendingReady.clear();
            s_tracks.clear();
            clearPauseState();
            s_lastUpdateTime = 0;
            s_seeked = false;
            s_awaitingResume = true;
            s_resetResumed = false;
            s_resetLevelZero = 0;
            s_seekWait = 0;
            s_clock.refreshFormat();
            if (s_frameIndex >= s_frameLengths.size()) {
                std::vector<double> lengths(s_frameLengths.begin(), s_frameLengths.end());
                s_frameLength = std::min(median(lengths), 0.05);
            }
            s_fixNext = !kCompare || (s_count % 2) == 1;
            s_advance = s_fixNext ? songSkip() : 0;
        }
    }
    ~ResetScope() { --s_insideReset; }
};

}  // namespace

class $modify(CCScheduler) {
    static void onModify(auto& self) {
        if (!self.setHookPriorityPre("cocos2d::CCScheduler::update", Priority::VeryEarly)) {
            log::warn("Failed to set hook priority for CCScheduler::update");
        }
    }
    void update(float dt) {
        double const t = now();
        double const length = t - s_frameStart;
        s_frameLengths[s_frameIndex++ % s_frameLengths.size()] = length;
        s_frameStart = t;
        s_realDelta = dt;
        s_clock.poll(s_frameStart);
        CCScheduler::update(dt);
    }
};

class $modify(FMODAudioEngine) {
    void setMusicTimeMS(unsigned int time, bool dontWait, int musicID) {
        if (s_insideReset == 0) return FMODAudioEngine::setMusicTimeMS(time, dontWait, musicID);
        if (musicID < 0) {
            // Practice checkpoints restore queued Prep songs via negative musicIDs; keep s_musicID
            // on the main channel and record a pending entry so Load Prep offsets the shift.
            auto it2 = m_audioState.m_queuedMusicForChannels2.find(musicID);
            auto it1 = m_audioState.m_queuedMusicForChannels1.find(musicID);
            FMODQueuedMusic const* q = it2 != m_audioState.m_queuedMusicForChannels2.end()
                ? &it2->second
                : (it1 != m_audioState.m_queuedMusicForChannels1.end() ? &it1->second : nullptr);
            if (!q) return FMODAudioEngine::setMusicTimeMS(time, dontWait, musicID);
            float const qPitch = q->m_pitch > 0.f ? q->m_pitch : 1.f;
            int const skipMs = s_fixNext ? computeSkipMs(kLead, effectivePitch(qPitch, this)) : 0;
            FMODAudioEngine::setMusicTimeMS(time + static_cast<unsigned int>(std::max(0, skipMs)), dontWait, musicID);
            if (s_fixNext && skipMs > 0) {
                PendingTrigger p;
                p.pitch = qPitch;
                p.fromReset = q->m_noPrepare;
                p.prep = !q->m_noPrepare;
                p.seeked = true;
                p.skipSongMs = skipMs;
                p.fixed = true;
                if (it2 != m_audioState.m_queuedMusicForChannels2.end()) s_pendingReady[musicID] = p;
                else s_pending[musicID] = p;
            }
            return;
        }
        double const t = now();
        double const gp = groupPitch(this);
        unsigned int const skipMs = static_cast<unsigned int>(std::lround(std::max(0.0, s_advance * gp * 1000.0)));
        FMODAudioEngine::setMusicTimeMS(time + skipMs, dontWait, musicID);
        s_seekWait += now() - t;
        s_seeked = true;
        s_musicID = musicID;
        TRACE("seek to {} ms + {}, song {}, waited {:.1f} ms", time, skipMs, musicID, s_seekWait * 1000);
    }

    void queueStartMusic(
        GDString audioFilename, float pitch, float unknown, float volume, bool loop,
        int start, int end, int fadeIn, int fadeOut, int musicID, bool p10,
        int channelID, bool noPrepare, bool dontReset
    ) {
        FMODAudioEngine::queueStartMusic(
            audioFilename, pitch, unknown, volume, loop,
            start, end, fadeIn, fadeOut, musicID, p10,
            channelID, noPrepare, dontReset
        );
        if (!s_activating.active) return;
        if (m_audioState.m_queuedMusicForChannels1.find(musicID) == m_audioState.m_queuedMusicForChannels1.end()) {
            s_pending.erase(musicID);
            return;
        }
        PendingTrigger p;
        p.due = s_activating.due;
        p.pitch = pitch > 0.f ? pitch : 1.f;
        p.fromReset = s_activating.fromReset;
        p.prep = !noPrepare;
        p.fixed = !kCompare || s_fixNext;
        s_pending[musicID] = p;
    }

    // Shift q.m_start only across GD's prepare seek, then restore it so setLoopPoints keeps the original loop start.
    void updateQueuedMusic() {
        std::vector<std::pair<int, int>> restoredStarts;
        double const t = now();

        for (auto& [id, q] : m_audioState.m_queuedMusicForChannels1) {
            auto pit = s_pending.find(id);
            if (pit == s_pending.end()) continue;
            auto& p = pit->second;

            if (p.paused) continue;
            if (!p.prep && p.due > 0 && t - p.due > kTriggerExpire) {
                s_pending.erase(pit);
                continue;
            }
            if (!isSoundReady(q.m_sound)) continue;

            if (q.m_queuedStatus == 0 && !p.seeked) {
                if (!p.fixed) continue;
                p.pitch = q.m_pitch > 0.f ? q.m_pitch : 1.f;
                double const effPitch = effectivePitch(p.pitch, this);
                int skipMs = 0;
                if (p.prep || !q.m_noPrepare) {
                    skipMs = computeSkipMs(kLead, effPitch);
                    p.plannedStart = 0;
                }
                else if (p.fromReset && !s_resetResumed) {
                    skipMs = computeSkipMs(kLead, effPitch, true);
                    p.plannedStart = 0;
                }
                else {
                    double const due = p.fromReset ? s_resetLevelZero : p.due;
                    if (due <= 0) continue;
                    p.due = due;
                    double const planned = (due + kLead >= t + kSeekLead) ? (due + kLead) : (t + kLead);
                    skipMs = computeSkipMs(planned - due, effPitch);
                    p.plannedStart = exactStartForSkip(due, skipMs, effPitch);
                }
                restoredStarts.emplace_back(id, q.m_start);
                q.m_start += skipMs;
                p.skipSongMs = skipMs;
                p.seeked = true;
            }
            else if (q.m_queuedStatus == 1 && q.m_noPrepare) {
                // Park ready reset-time triggers in m_queuedMusicForChannels2 until resumeAudio runs.
                if (p.fixed && p.fromReset && !s_resetResumed) {
                    q.m_noPrepare = false;
                    p.parkedForReset = true;
                }
                else if (p.fixed && p.seeked && !p.retriedSeek && p.plannedStart > 0 && t + kMinLead > p.plannedStart) {
                    double const due = p.fromReset ? s_resetLevelZero : p.due;
                    if (due > 0) {
                        double const effPitch = effectivePitch(p.pitch, this);
                        double const newPlanned = t + kLead;
                        int const newSkipMs = computeSkipMs(newPlanned - due, effPitch);
                        if (auto ch = getActiveMusicChannel(id)) {
                            auto mit = m_fmodMusic.find(id);
                            bool const isOgg = mit != m_fmodMusic.end() && mit->second.m_ogg;
                            int const pos = (isOgg ? 0 : 40) + m_musicOffset + q.m_start + newSkipMs;
                            if (ch->setPosition(static_cast<unsigned int>(std::max(0, pos)), FMOD_TIMEUNIT_MS) == FMOD_OK) {
                                p.skipSongMs = newSkipMs;
                                p.plannedStart = exactStartForSkip(due, newSkipMs, effPitch);
                                p.retriedSeek = true;
                            }
                        }
                    }
                }
            }
        }

        FMODAudioEngine::updateQueuedMusic();

        for (auto const& [id, origStart] : restoredStarts) {
            if (auto it = m_audioState.m_queuedMusicForChannels1.find(id); it != m_audioState.m_queuedMusicForChannels1.end()) {
                it->second.m_start = origStart;
            }
        }

        for (auto it = s_pending.begin(); it != s_pending.end(); ) {
            bool const in1 = m_audioState.m_queuedMusicForChannels1.find(it->first) != m_audioState.m_queuedMusicForChannels1.end();
            if (!in1) {
                if (m_audioState.m_queuedMusicForChannels2.find(it->first) != m_audioState.m_queuedMusicForChannels2.end()) {
                    s_pendingReady[it->first] = it->second;
                }
                it = s_pending.erase(it);
            }
            else {
                ++it;
            }
        }
        for (auto it = s_pendingReady.begin(); it != s_pendingReady.end(); ) {
            if (m_audioState.m_queuedMusicForChannels2.find(it->first) == m_audioState.m_queuedMusicForChannels2.end()) {
                it = s_pendingReady.erase(it);
            }
            else {
                ++it;
            }
        }
    }

    void triggerQueuedMusic(FMODQueuedMusic music) {
        auto takePending = [&](std::unordered_map<int, PendingTrigger>& primary,
                               std::unordered_map<int, PendingTrigger>& fallback) -> std::optional<PendingTrigger> {
            if (auto it = primary.find(music.m_musicID); it != primary.end()) {
                auto p = it->second;
                primary.erase(it);
                return p;
            }
            if (auto it = fallback.find(music.m_musicID); it != fallback.end()) {
                auto p = it->second;
                fallback.erase(it);
                return p;
            }
            return std::nullopt;
        };
        auto opt = music.m_noPrepare ? takePending(s_pending, s_pendingReady) : takePending(s_pendingReady, s_pending);
        if (opt) {
            auto const& p = *opt;
            double const due = (p.fromReset && s_resetResumed) ? s_resetLevelZero : p.due;
            if (due > 0 && ((p.fixed && p.seeked) || kMeasure)) {
                StartingTrigger st;
                st.active = true;
                st.channelID = music.m_stopMusic ? music.m_channelID : music.m_musicID;
                st.due = due;
                st.skipSongMs = p.skipSongMs;
                st.pitch = p.pitch > 0.f ? p.pitch : (music.m_pitch > 0.f ? music.m_pitch : 1.f);
                st.fixed = p.fixed && p.seeked;
                st.startTime = st.fixed ? exactStartForSkip(due, st.skipSongMs, effectivePitch(st.pitch, this)) : 0;
                s_startingTrigger = st;
            }
        }
        FMODAudioEngine::triggerQueuedMusic(music);
        s_startingTrigger.active = false;
    }

    void startMusic(int start, int end, int fadeIn, int fadeOut, bool loop, int musicID, bool noResume, bool dontReset) {
        if (!s_startingTrigger.active || musicID != s_startingTrigger.channelID) {
            return FMODAudioEngine::startMusic(start, end, fadeIn, fadeOut, loop, musicID, noResume, dontReset);
        }
        auto const st = s_startingTrigger;
        s_startingTrigger.active = false;

        if (!getActiveMusicChannel(musicID)) {
            return FMODAudioEngine::startMusic(start, end, fadeIn, fadeOut, loop, musicID, noResume, dontReset);
        }

        // Keep the channel paused while GD configures loops, then convert targetMaster into parent DSP clock units.
        FMODAudioEngine::startMusic(start, end, fadeIn, fadeOut, loop, musicID, true, dontReset);

        auto channel = getActiveMusicChannel(musicID);
        if (!channel) return;

        double const grpPitch = groupPitch(this);
        double const parentRate = s_clock.rate * grpPitch;
        double const chPitch = st.pitch > 0.f ? static_cast<double>(st.pitch) : 1.0;
        double const effPitch = chPitch * grpPitch;
        unsigned int actualPcm = 0;
        bool const hasActualPcm = channel->getPosition(&actualPcm, FMOD_TIMEUNIT_PCM) == FMOD_OK;
        double effectiveSkipMs = static_cast<double>(st.skipSongMs);

        // Compensate for MP3/codec seek rounding by checking the actual decoded PCM position.
        if (st.fixed && hasActualPcm) {
            FMOD::Sound* sound = nullptr;
            float defaultFreq = 0.f;
            if (channel->getCurrentSound(&sound) == FMOD_OK && sound &&
                sound->getDefaults(&defaultFreq, nullptr) == FMOD_OK && defaultFreq > 0.f) {
                auto mit = m_fmodMusic.find(musicID);
                bool const isOgg = mit != m_fmodMusic.end() && mit->second.m_ogg;
                int const expectedPosMs = std::max(0, (isOgg ? 0 : 40) + m_musicOffset + start + st.skipSongMs);
                double const actualSongMs = (static_cast<double>(actualPcm) / static_cast<double>(defaultFreq)) * 1000.0;
                double const seekErrMs = actualSongMs - static_cast<double>(expectedPosMs);
                if (std::abs(seekErrMs) <= 40.0) {
                    effectiveSkipMs = std::max(0.0, static_cast<double>(st.skipSongMs) + seekErrMs);
                }
                else if (actualPcm == 0 && expectedPosMs > 0) {
                    effectiveSkipMs = 0.0;
                }
            }
        }

        int totalEnd = end > start ? end : 0;
        if (st.fixed && !loop && fadeOut > 0 && totalEnd <= 0) {
            FMOD::Sound* sound = nullptr;
            unsigned int lenMs = 0;
            if (channel->getCurrentSound(&sound) == FMOD_OK && sound &&
                sound->getLength(&lenMs, FMOD_TIMEUNIT_MS) == FMOD_OK) {
                totalEnd = static_cast<int>(lenMs);
            }
        }

        double targetMaster = 0;
        if (st.fixed) {
            double const t = now();
            double const adjustedStart = exactStartForSkip(st.due, effectiveSkipMs, effPitch);
            double const startTime = std::max(adjustedStart, t + kMinLead);
            auto origin = s_clock.origin();
            unsigned long long masterClock = 0;
            unsigned long long parentClock = 0;
            unsigned long long groupStart = 0;

            {
                DspLock lock(m_system);
                if (auto master = AudioClock::master()) master->getDSPClock(&masterClock, nullptr);
                channel->getDSPClock(nullptr, &parentClock);
                if (m_backgroundMusicChannel) m_backgroundMusicChannel->getDelay(&groupStart, nullptr, nullptr);

                targetMaster = origin ? *origin + s_clock.rate * startTime
                                      : static_cast<double>(masterClock) + s_clock.rate * (startTime - t);
                double const effectiveMaster = std::max(static_cast<double>(masterClock), static_cast<double>(groupStart));
                targetMaster = std::floor(std::max(targetMaster, std::max(static_cast<double>(masterClock) + s_clock.block, effectiveMaster)));

                double const deltaSamples = std::max(0.0, targetMaster - effectiveMaster);
                // FMOD's parent DSP clock ticks at s_clock.rate * groupPitch.
                unsigned long long const targetParent = parentClock +
                    static_cast<unsigned long long>(std::llround(deltaSamples * grpPitch));

                // GD ignores end <= start and plays to the end of the track.
                if (!loop && end > start) {
                    double const remSec = std::max(0.0, (static_cast<double>(end - start) - effectiveSkipMs) / 1000.0 / effPitch);
                    unsigned long long const stopParent = targetParent + static_cast<unsigned long long>(std::llround(remSec * parentRate));
                    channel->setDelay(targetParent, stopParent, true);
                }
                else {
                    channel->setDelay(targetParent, 0, false);
                }

                if (fadeIn > 0 || (!loop && fadeOut > 0)) {
                    channel->removeFadePoints(0, std::numeric_limits<unsigned long long>::max());
                    if (fadeIn > 0) {
                        double const fadeInSec = fadeIn / 1000.0;
                        // GD sets fade durations in parent ticks at s_clock.rate (without groupPitch) so fades scale with Time Warp.
                        double const skippedGroupSec = effectiveSkipMs / 1000.0 / chPitch;
                        if (skippedGroupSec < fadeInSec) {
                            float const startVol = static_cast<float>(std::clamp(skippedGroupSec / fadeInSec, 0.0, 1.0));
                            channel->addFadePoint(targetParent, startVol);
                            channel->addFadePoint(
                                targetParent + static_cast<unsigned long long>(std::llround((fadeInSec - skippedGroupSec) * s_clock.rate)),
                                1.0f);
                        }
                    }
                    if (!loop && fadeOut > 0 && totalEnd > start) {
                        double const remSec = std::max(0.0, (static_cast<double>(totalEnd - start) - effectiveSkipMs) / 1000.0 / effPitch);
                        unsigned long long const fadeEnd = targetParent + static_cast<unsigned long long>(std::llround(remSec * parentRate));
                        unsigned long long const fadeSamples = static_cast<unsigned long long>(std::llround((fadeOut / 1000.0) * s_clock.rate));
                        unsigned long long const fadeStart = fadeEnd > fadeSamples ? fadeEnd - fadeSamples : targetParent;
                        channel->addFadePoint(fadeStart, 1.0f);
                        channel->addFadePoint(fadeEnd, 0.0f);
                    }
                }
            }
        }

        if (st.fixed && targetMaster > 0.0 && hasActualPcm) {
            seedTrack(musicID, channel, targetMaster, actualPcm, effectiveChannelRate(channel, m_backgroundMusicChannel));
        }

        if constexpr (kMeasure) {
            beginTriggerMeasure(this, channel, musicID, st, effectiveSkipMs, targetMaster, actualPcm, effPitch);
        }

        if (!noResume) channel->setPaused(false);
    }
};

class $modify(GJBaseGameLayer) {
    // Careful: GD's own code never uses `this` in pauseAudio or resumeAudio, so its callers leave garbage in it.
    void pauseAudio() {
        auto engine = FMODAudioEngine::sharedEngine();
        auto layer = PlayLayer::get();
        // If the player paused again during the 2-frame resume countdown, keep the original freeze snapshot.
        if (s_pausedStateValid) {
            GJBaseGameLayer::pauseAudio();
            return;
        }
        clearPauseState();

        if (layer && engine && engine->m_system && !layer->m_playerDied && !s_seeked && !s_awaitingResume && s_lastUpdateTime > 0.0) {
            auto pauseMap = [&](std::unordered_map<int, PendingTrigger>& map) {
                for (auto& [id, p] : map) {
                    if (!p.prep && !p.paused && p.due > 0.0) {
                        p.paused = true;
                        p.pausedOffset = s_lastUpdateTime - p.due;
                    }
                }
            };
            pauseMap(s_pending);
            pauseMap(s_pendingReady);

            if (s_fixNext || kMeasure) {
                double const tNow = now();
                auto origin = s_clock.origin();
                auto musicGroup = engine->m_backgroundMusicChannel;
                // pauseGame resets m_backgroundMusicChannel pitch to 1 before calling pauseAudio.
                double const activeGroupPitch = s_inPauseGame ? s_prePauseGroupPitch : groupPitch(engine);

                struct ActiveCh {
                    int id;
                    FMOD::Channel* ch;
                    double songRate;
                    unsigned long long parentClock = 0;
                    unsigned long long delayStart = 0;
                    unsigned long long delayEnd = 0;
                    bool stopCh = true;
                    unsigned int pcm = 0;
                    bool ok = false;
                };
                std::vector<ActiveCh> active;
                for (auto const& [id, music] : engine->m_fmodMusic) {
                    if (id < 0) continue;
                    auto ch = engine->getActiveMusicChannel(id);
                    if (!ch) continue;
                    bool isPlaying = false;
                    bool isPaused = false;
                    if (ch->isPlaying(&isPlaying) != FMOD_OK || !isPlaying) continue;
                    if (ch->getPaused(&isPaused) != FMOD_OK || isPaused) continue;
                    active.push_back({id, ch, effectiveChannelRate(ch, activeGroupPitch)});
                }

                unsigned long long masterClock = 0;
                unsigned long long groupStart = 0;
                if (!active.empty()) {
                    DspLock lock(engine->m_system);
                    if (auto master = AudioClock::master()) master->getDSPClock(&masterClock, nullptr);
                    if (musicGroup) musicGroup->getDelay(&groupStart, nullptr, nullptr);
                    for (auto& item : active) {
                        item.ch->getDSPClock(nullptr, &item.parentClock);
                        item.ch->getDelay(&item.delayStart, &item.delayEnd, &item.stopCh);
                        item.ok = item.ch->getPosition(&item.pcm, FMOD_TIMEUNIT_PCM) == FMOD_OK;
                    }
                }

                double const freezeMaster = origin
                    ? (*origin + s_clock.rate * s_lastUpdateTime)
                    : (static_cast<double>(masterClock) - s_clock.rate * std::max(0.0, tNow - s_lastUpdateTime));
                double const effectiveMaster = std::max(static_cast<double>(masterClock), static_cast<double>(groupStart));

                for (auto const& item : active) {
                    if (!item.ok) continue;
                    double masterAtPcmZero = 0.0;
                    if (item.delayStart > item.parentClock) {
                        double const startMaster = effectiveMaster +
                            static_cast<double>(item.delayStart - item.parentClock) / activeGroupPitch;
                        masterAtPcmZero = startMaster - static_cast<double>(item.pcm) * (s_clock.rate / item.songRate);
                    }
                    else if (auto it = s_tracks.find(item.id); it != s_tracks.end() && it->second.valid &&
                             it->second.channel == item.ch && std::abs(it->second.songRate - item.songRate) <= 1e-3) {
                        masterAtPcmZero = it->second.masterAtPcmZero;
                    }
                    else {
                        masterAtPcmZero = effectiveMaster - static_cast<double>(item.pcm) * (s_clock.rate / item.songRate);
                    }

                    PausedChannel sc;
                    sc.musicID = item.id;
                    sc.channel = item.ch;
                    sc.songRate = item.songRate;
                    sc.groupPitch = activeGroupPitch;
                    sc.exactPcmAtFreeze = (freezeMaster - masterAtPcmZero) * (item.songRate / s_clock.rate);
                    sc.desiredPcmUnwrapped = sc.exactPcmAtFreeze;
                    sc.pcmAtPause = item.pcm;

                    FMOD::Sound* sound = nullptr;
                    if (item.ch->getCurrentSound(&sound) == FMOD_OK && sound) {
                        sound->getLength(&sc.lengthPcm, FMOD_TIMEUNIT_PCM);
                    }
                    sc.looping = readChannelLoop(item.ch, sc.loopStart, sc.loopEnd);
                    if (item.delayEnd > 0) {
                        double const stopMaster = effectiveMaster + (item.delayEnd >= item.parentClock
                            ? static_cast<double>(item.delayEnd - item.parentClock)
                            : -static_cast<double>(item.parentClock - item.delayEnd)) / activeGroupPitch;
                        sc.hasStop = true;
                        sc.stopChannels = item.stopCh;
                        sc.remStopSec = (stopMaster - freezeMaster) / s_clock.rate;
                    }
                    unsigned int numFade = 0;
                    if (item.ch->getFadePoints(&numFade, nullptr, nullptr) == FMOD_OK && numFade > 0) {
                        std::vector<unsigned long long> clocks(numFade);
                        std::vector<float> vols(numFade);
                        if (item.ch->getFadePoints(&numFade, clocks.data(), vols.data()) == FMOD_OK) {
                            sc.fadePointsSec.reserve(numFade);
                            for (unsigned int i = 0; i < numFade; ++i) {
                                double const ptMaster = effectiveMaster + (clocks[i] >= item.parentClock
                                    ? static_cast<double>(clocks[i] - item.parentClock)
                                    : -static_cast<double>(item.parentClock - clocks[i])) / activeGroupPitch;
                                sc.fadePointsSec.emplace_back((ptMaster - freezeMaster) / s_clock.rate, vols[i]);
                            }
                        }
                    }
                    s_pausedChannels.push_back(std::move(sc));
                }
                if (!s_pausedChannels.empty()) {
                    s_pausedStateValid = true;
                    s_pausedFixed = s_fixNext;
                }
            }
        }

        GJBaseGameLayer::pauseAudio();
    }

    void resumeAudio() {
        auto engine = FMODAudioEngine::sharedEngine();
        auto music = engine ? engine->m_backgroundMusicChannel : nullptr;
        auto layer = PlayLayer::get();
        if (!music) return GJBaseGameLayer::resumeAudio();
        if (!s_seeked || !layer) {
            if (layer && !s_awaitingResume) {
                double const resumeZero = s_frameStart - s_realDelta;
                if (s_pausedStateValid) {
                    bool const fixedPause = s_pausedFixed;
                    auto paused = std::move(s_pausedChannels);
                    clearPauseState();

                    struct ResolvedPause {
                        PausedChannel sc;
                        unsigned int actualPcm = 0;
                        double actualUnwrapped = 0;
                        double targetMaster = 0;
                    };
                    std::vector<ResolvedPause> resolved;

                    if (fixedPause) {
                        for (auto& sc : paused) {
                            if (!sc.channel || engine->getActiveMusicChannel(sc.musicID) != sc.channel) {
                                sc.channel = nullptr;
                                continue;
                            }
                            if (!sc.seekIssued) {
                                if (!issuePauseSeek(sc, kLead)) {
                                    // Seek failed even on resume: fall back to current paused position rather than dropping the channel.
                                    sc.desiredPcmUnwrapped = static_cast<double>(sc.pcmAtPause);
                                    sc.seekIssued = true;
                                    sc.seekSkipped = true;
                                }
                            }
                        }
                        waitPausedSeeksReady(paused, 0.010);

                        for (auto& sc : paused) {
                            if (!sc.channel) continue;
                            if (sc.pastEnd) {
                                sc.channel->stop();
                                continue;
                            }
                            unsigned int actualPcm = 0;
                            if (sc.channel->getPosition(&actualPcm, FMOD_TIMEUNIT_PCM) != FMOD_OK) continue;
                            double actualUnwrapped = unwrapPausedPcm(sc, actualPcm);
                            double exactStart = resumeZero + (actualUnwrapped - sc.exactPcmAtFreeze) / sc.songRate;
                            if (exactStart < now() + kMinLead) {
                                double const retryLead = (now() + kLead) - resumeZero;
                                if (issuePauseSeek(sc, retryLead)) {
                                    if (sc.pastEnd) {
                                        sc.channel->stop();
                                        continue;
                                    }
                                    if (!sc.seekSkipped) waitSoundReady(sc.channel, 0.010);
                                    if (sc.channel->getPosition(&actualPcm, FMOD_TIMEUNIT_PCM) == FMOD_OK) {
                                        actualUnwrapped = unwrapPausedPcm(sc, actualPcm);
                                        exactStart = resumeZero + (actualUnwrapped - sc.exactPcmAtFreeze) / sc.songRate;
                                    }
                                }
                            }
                            // exactPcmAtFreeze already includes the initial syncBias, so only advance by kLead here.
                            double const tNow = now();
                            double const startTime = std::max(exactStart, tNow + kMinLead);
                            double const counter = AudioClock::samplesNow();
                            auto origin = s_clock.origin();
                            double target = origin ? *origin + s_clock.rate * startTime
                                                   : counter + s_clock.rate * (startTime - tNow);
                            target = std::round(std::max(target, counter + s_clock.block));
                            resolved.push_back({std::move(sc), actualPcm, actualUnwrapped, target});
                        }
                    }

                    if (!resolved.empty()) {
                        // Delaying the music group to baseTarget freezes parentClock until baseTarget;
                        // hold lockDSP so parentClock cannot advance while setting group + channel delays.
                        double baseTarget = resolved[0].targetMaster;
                        for (auto const& r : resolved) baseTarget = std::min(baseTarget, r.targetMaster);
                        {
                            DspLock lock(engine->m_system);
                            unsigned long long parentClock = 0;
                            resolved[0].sc.channel->getDSPClock(nullptr, &parentClock);
                            music->setDelay(static_cast<unsigned long long>(baseTarget), 0, false);

                            for (auto const& r : resolved) {
                                double const parentRate = s_clock.rate * r.sc.groupPitch;
                                unsigned long long const deltaFromBase = static_cast<unsigned long long>(
                                    std::llround(std::max(0.0, r.targetMaster - baseTarget) * r.sc.groupPitch));
                                unsigned long long const chStartParent = parentClock + deltaFromBase;
                                double const advanceSec = (r.actualUnwrapped - r.sc.exactPcmAtFreeze) / r.sc.songRate;

                                if (r.sc.hasStop) {
                                    double const remStopAfterStart = std::max(0.0, r.sc.remStopSec - advanceSec);
                                    unsigned long long const stopParent = chStartParent +
                                        static_cast<unsigned long long>(std::llround(remStopAfterStart * parentRate));
                                    r.sc.channel->setDelay(chStartParent, stopParent, r.sc.stopChannels);
                                }
                                else if (deltaFromBase > 0) {
                                    r.sc.channel->setDelay(chStartParent, 0, false);
                                }
                                else {
                                    r.sc.channel->setDelay(0, 0, false);
                                }
                                restoreFadePoints(r.sc, chStartParent, advanceSec, parentRate);
                                seedTrack(r.sc.musicID, r.sc.channel, r.targetMaster, r.actualPcm, r.sc.songRate);
                            }
                        }

                        GJBaseGameLayer::resumeAudio();
                        if constexpr (kMeasure) {
                            for (auto const& r : resolved) {
                                double const advanceSec = (r.actualUnwrapped - r.sc.exactPcmAtFreeze) / r.sc.songRate;
                                beginPauseMeasure(r.sc.channel, r.sc.musicID, true, resumeZero, advanceSec, r.targetMaster, r.actualPcm, r.sc.songRate);
                            }
                        }
                        flushPausedTriggers(engine, resumeZero);
                        return;
                    }

                    music->setDelay(0, 0, false);
                    if constexpr (kMeasure) {
                        if (!fixedPause) {
                            for (auto const& sc : paused) {
                                if (!sc.channel || engine->getActiveMusicChannel(sc.musicID) != sc.channel) continue;
                                unsigned int actualPcm = 0;
                                if (sc.channel->getPosition(&actualPcm, FMOD_TIMEUNIT_PCM) != FMOD_OK) continue;
                                double const actualUnwrapped = unwrapPausedPcm(sc, actualPcm);
                                double const advanceSec = (actualUnwrapped - sc.exactPcmAtFreeze) / sc.songRate;
                                beginPauseMeasure(sc.channel, sc.musicID, false, resumeZero, advanceSec, 0.0, actualPcm, sc.songRate);
                            }
                        }
                    }
                    GJBaseGameLayer::resumeAudio();
                    flushPausedTriggers(engine, resumeZero);
                    return;
                }

                // Unpause pending triggers even if no music channel was active when paused.
                music->setDelay(0, 0, false);
                GJBaseGameLayer::resumeAudio();
                flushPausedTriggers(engine, resumeZero);
                return;
            }

            clearPauseState();
            music->setDelay(0, 0, false);   // not a respawn or tracked pause (editor, etc.): plain start
            GJBaseGameLayer::resumeAudio();
            if (layer && s_awaitingResume) {
                s_resetLevelZero = s_frameStart - s_realDelta;
                s_resetResumed = true;
                s_awaitingResume = false;
                flushResetTriggers(engine);
            }
            return;
        }

        clearPauseState();
        s_seeked = false;
        s_awaitingResume = false;
        s_resetLevelZero = s_frameStart - s_realDelta;
        s_resetResumed = true;
        ++s_count;
        auto& a = s_attempt;
        a = Attempt{};
        a.fixed = s_fixNext;
        a.advance = s_advance;
        a.levelStart = layer->m_gameState.m_levelTime + layer->m_extraDelta;
        a.firstDelta = s_realDelta;
        a.channel = engine->getActiveMusicChannel(s_musicID);
        if (a.channel) {
            a.channel->getPosition(&a.position, FMOD_TIMEUNIT_PCM);
            a.songRate = effectiveChannelRate(a.channel, music);
        }

        if (a.fixed) {
            // The level's time zero is one real frame delta before this frame, however long that was.
            double const t = now();
            double const start = std::max(s_frameStart - s_realDelta + kLead, t + kMinLead);
            double const counter = AudioClock::samplesNow();
            auto origin = s_clock.origin();
            double target = origin ? *origin + s_clock.rate * start
                                   : counter + s_clock.rate * (start - t);
            target = std::max(target, counter + s_clock.block);
            a.target = std::floor(target);
            music->setDelay(static_cast<unsigned long long>(a.target), 0, false);
            for (auto const& [id, m] : engine->m_fmodMusic) {
                if (id < 0) continue;
                auto ch = engine->getActiveMusicChannel(id);
                if (!ch) continue;
                unsigned int pos = 0;
                if (ch->getPosition(&pos, FMOD_TIMEUNIT_PCM) == FMOD_OK) {
                    seedTrack(id, ch, a.target, pos, effectiveChannelRate(ch, music));
                }
            }
        }
        else {
            music->setDelay(0, 0, false);
        }

        GJBaseGameLayer::resumeAudio();
        a.resumedAt = now();
        a.active = kMeasure && a.channel != nullptr;
        TRACE("resume: fixed {}, channel {}, position {}, song rate {}", a.fixed, a.channel != nullptr, a.position, a.songRate);
        flushResetTriggers(engine);
    }

    void update(float dt) {
        s_delta = dt;
        s_levelTimeBefore = m_gameState.m_levelTime;
        s_extraDeltaBefore = m_extraDelta;
        s_inUpdate = true;
        GJBaseGameLayer::update(dt);
        s_inUpdate = false;

        auto layer = PlayLayer::get();
        bool const isPlayLayer = layer && static_cast<GJBaseGameLayer*>(layer) == this;
        bool const stepped = m_gameState.m_levelTime > s_levelTimeBefore || m_extraDelta > s_extraDeltaBefore;

        if (isPlayLayer && !m_playerDied && stepped) {
            s_lastUpdateTime = s_frameStart;
            if (auto engine = FMODAudioEngine::sharedEngine(); engine && engine->m_system) {
                auto musicGroup = engine->m_backgroundMusicChannel;
                double const grpPitch = groupPitch(engine);
                std::vector<std::pair<int, FMOD::Channel*>> unsettled;

                // Keep seeded channels lock-free; only take lockDSP for unseeded, externally seeked, or re-pitched ones.
                for (auto const& [id, music] : engine->m_fmodMusic) {
                    if (id < 0) continue;
                    auto ch = engine->getActiveMusicChannel(id);
                    if (!ch) continue;
                    bool isPlaying = false;
                    bool isPaused = false;
                    if (ch->isPlaying(&isPlaying) != FMOD_OK || !isPlaying) continue;
                    if (ch->getPaused(&isPaused) != FMOD_OK || isPaused) continue;

                    double const songRate = effectiveChannelRate(ch, grpPitch);
                    unsigned int pcm = 0;
                    if (ch->getPosition(&pcm, FMOD_TIMEUNIT_PCM) != FMOD_OK) continue;

                    auto& tr = s_tracks[id];
                    if (tr.channel != ch || std::abs(tr.songRate - songRate) > 1e-3) {
                        tr = ChannelTrack{};
                        tr.channel = ch;
                        tr.songRate = songRate;
                        tr.lastPcm = pcm;
                        tr.looping = readChannelLoop(ch, tr.loopStart, tr.loopEnd);
                        unsettled.emplace_back(id, ch);
                    }
                    else if (tr.settled) {
                        if (pcm < tr.lastPcm) {
                            if (tr.looping && tr.loopEnd > tr.loopStart) {
                                tr.masterAtPcmZero += static_cast<double>(tr.loopEnd - tr.loopStart) * (s_clock.rate / songRate);
                                tr.lastPcm = pcm;
                                double const approxEst = AudioClock::samplesNow() - static_cast<double>(pcm) * (s_clock.rate / songRate);
                                if (std::abs(approxEst - tr.masterAtPcmZero) > 6.0 * s_clock.block) {
                                    tr.settled = false;
                                    tr.valid = false;
                                    tr.settleSamples = 0;
                                    unsettled.emplace_back(id, ch);
                                }
                            }
                            else {
                                tr.settled = false;
                                tr.valid = false;
                                tr.settleSamples = 0;
                                tr.lastPcm = pcm;
                                unsettled.emplace_back(id, ch);
                            }
                        }
                        else if (pcm > tr.lastPcm) {
                            double const approxEst = AudioClock::samplesNow() - static_cast<double>(pcm) * (s_clock.rate / songRate);
                            if (std::abs(approxEst - tr.masterAtPcmZero) > 6.0 * s_clock.block) {
                                tr.settled = false;
                                tr.valid = false;
                                tr.settleSamples = 0;
                                unsettled.emplace_back(id, ch);
                            }
                            tr.lastPcm = pcm;
                        }
                    }
                    else {
                        unsettled.emplace_back(id, ch);
                    }
                }

                if (!unsettled.empty()) {
                    DspLock lock(engine->m_system);
                    unsigned long long masterClock = 0;
                    if (auto master = AudioClock::master()) master->getDSPClock(&masterClock, nullptr);
                    unsigned long long groupStart = 0;
                    if (musicGroup) musicGroup->getDelay(&groupStart, nullptr, nullptr);
                    if (groupStart <= masterClock) {
                        double const counter = static_cast<double>(masterClock);
                        for (auto const& [id, ch] : unsettled) {
                            unsigned long long parentClock = 0;
                            unsigned long long delayStart = 0;
                            ch->getDSPClock(nullptr, &parentClock);
                            ch->getDelay(&delayStart, nullptr, nullptr);
                            if (delayStart > parentClock) continue;

                            unsigned int pcm = 0;
                            if (ch->getPosition(&pcm, FMOD_TIMEUNIT_PCM) != FMOD_OK) continue;
                            auto& tr = s_tracks[id];
                            double const est = counter - static_cast<double>(pcm) * (s_clock.rate / tr.songRate);
                            if (!tr.valid) {
                                tr.masterAtPcmZero = est;
                                tr.lastPcm = pcm;
                                tr.valid = true;
                                tr.settleSamples = 1;
                            }
                            else if (pcm > tr.lastPcm) {
                                if (std::abs(est - tr.masterAtPcmZero) > 4.0 * s_clock.block) {
                                    tr.masterAtPcmZero = est;
                                    tr.settleSamples = 0;
                                }
                                else if (est < tr.masterAtPcmZero) {
                                    tr.masterAtPcmZero = est;
                                }
                                tr.lastPcm = pcm;
                                if (++tr.settleSamples >= 20) tr.settled = true;
                            }
                            else if (pcm < tr.lastPcm) {
                                tr.masterAtPcmZero = est;
                                tr.lastPcm = pcm;
                                tr.settleSamples = 1;
                            }
                        }
                    }
                }
            }
        }

        if constexpr (kMeasure) {
            if (isPlayLayer && (!s_triggerMeasures.empty() || s_attempt.active)) {
                auto engine = FMODAudioEngine::sharedEngine();
                if (engine && engine->m_system) {
                    double counter = 0;
                    std::vector<std::pair<bool, unsigned int>> trigReads(s_triggerMeasures.size(), {false, 0});
                    bool attemptReadOk = false;
                    unsigned int attemptPcm = 0;

                    {
                        DspLock lock(engine->m_system);
                        counter = AudioClock::samplesNow();
                        for (size_t i = 0; i < s_triggerMeasures.size(); ++i) {
                            auto const& m = s_triggerMeasures[i];
                            if (!m.active || m_playerDied) continue;
                            if (engine->getActiveMusicChannel(m.channelID) != m.channel) continue;
                            unsigned int p = 0;
                            if (m.channel->getPosition(&p, FMOD_TIMEUNIT_PCM) == FMOD_OK) {
                                trigReads[i] = {true, p};
                            }
                        }
                        auto const& a = s_attempt;
                        if (a.active && m_gameState.m_timeWarp == 1.f && !m_playerDied &&
                            engine->getActiveMusicChannel(s_musicID) == a.channel) {
                            attemptReadOk = a.channel->getPosition(&attemptPcm, FMOD_TIMEUNIT_PCM) == FMOD_OK;
                        }
                    }

                    for (size_t i = 0; i < s_triggerMeasures.size(); ++i) {
                        auto& m = s_triggerMeasures[i];
                        if (!m.active) continue;
                        if (m_playerDied || engine->getActiveMusicChannel(m.channelID) != m.channel) {
                            finishTriggerMeasure(m, layer);
                            continue;
                        }
                        if (!trigReads[i].first) {
                            m.active = false;
                            continue;
                        }
                        unsigned int const p = trigReads[i].second;
                        if (p > m.position + 2 * s_clock.block) {
                            double const start = counter - (p - m.position) * s_clock.rate / m.songRate;
                            if (m.startSample <= 0 || start < m.startSample) m.startSample = start;
                        }
                        if (now() - m.resumedAt > kMeasureFor) finishTriggerMeasure(m, layer);
                    }
                    std::erase_if(s_triggerMeasures, [](TriggerMeasure const& m) { return !m.active; });

                    auto& a = s_attempt;
                    if (a.active) {
                        if (m_gameState.m_timeWarp != 1.f) {
                            a.active = false;
                        }
                        else if (m_playerDied || engine->getActiveMusicChannel(s_musicID) != a.channel) {
                            finishAttempt(layer);
                        }
                        else if (!attemptReadOk) {
                            a.active = false;
                        }
                        else {
                            double const level = m_gameState.m_levelTime + m_extraDelta - a.levelStart;
                            a.levelZero.push_back(s_frameStart - level);

                            // Output sample the song began on = counter now minus samples played so far. The position
                            // can lag the counter by a block, never lead it, so the smallest value is the real one.
                            if (attemptPcm > a.position + 2 * s_clock.block) {
                                double const start = counter - (attemptPcm - a.position) * s_clock.rate / a.songRate;
                                if (a.startSample <= 0 || start < a.startSample) a.startSample = start;
                            }
                            if (now() - a.resumedAt > kMeasureFor) finishAttempt(layer);
                        }
                    }
                }
            }
            else if (s_attempt.active && !isPlayLayer) {
                s_attempt.active = false;
            }
        }
    }

    void activateSongTrigger(SongTriggerGameObject* object) {
        auto layer = PlayLayer::get();
        if (!object || !layer || static_cast<GJBaseGameLayer*>(layer) != this) {
            return GJBaseGameLayer::activateSongTrigger(object);
        }

        bool const fromReset = s_insideReset > 0;
        double triggerDue = 0;
        if (!fromReset) {
            if (s_inUpdate) {
                double const tw = m_gameState.m_timeWarp > 0.f ? static_cast<double>(m_gameState.m_timeWarp) : 1.0;
                double const scale = (s_realDelta > 1e-6 && s_delta > 0.0) ? (s_delta / s_realDelta) : tw;
                double const scaledOffset = (m_gameState.m_levelTime - s_levelTimeBefore) * tw - s_extraDeltaBefore;
                double const offset = std::clamp(scaledOffset / scale, -0.05, std::max(s_realDelta, 0.05));
                triggerDue = (s_frameStart - s_realDelta) + offset;
            }
            else {
                triggerDue = now();
            }
        }

        if (object->m_loadPrep) {
            // GD keys queued song triggers by ~songChannel until triggerQueuedMusic swaps to songChannel.
            int const queueID = ~object->m_songChannel;
            auto engine = FMODAudioEngine::sharedEngine();
            auto updateLoaded = [&](std::unordered_map<int, PendingTrigger>& map) -> bool {
                auto it = map.find(queueID);
                if (it == map.end()) return false;
                auto& p = it->second;
                p.due = triggerDue;
                p.fromReset = fromReset;
                p.prep = false;
                if (p.seeked && !fromReset) {
                    p.plannedStart = exactStartForSkip(triggerDue, p.skipSongMs, effectivePitch(p.pitch, engine));
                }
                return true;
            };
            if (!updateLoaded(s_pendingReady)) updateLoaded(s_pending);
            GJBaseGameLayer::activateSongTrigger(object);
            return;
        }

        auto const prev = s_activating;
        s_activating = ActivatingTrigger{true, triggerDue, fromReset};
        GJBaseGameLayer::activateSongTrigger(object);
        s_activating = prev;
    }
};

class $modify(PlayLayer) {
    void setupHasCompleted() { ResetScope scope; PlayLayer::setupHasCompleted(); }
    void resetLevel() { ResetScope scope; PlayLayer::resetLevel(); }

    // Also runs on its own, after the reset: on the first attempt (startGame) and when a startpos
    // switcher changes position. It belongs to the attempt that was just set up, so it keeps that
    // attempt's shift instead of picking a new one.
    void startMusic() {
        ++s_insideReset;
        PlayLayer::startMusic();
        --s_insideReset;
    }

    void pauseGame(bool unfocused) {
        finishAttempt(this);
        finishTriggerMeasures(this);
        auto engine = FMODAudioEngine::sharedEngine();
        double const prevPitch = s_prePauseGroupPitch;
        bool const prevInPause = s_inPauseGame;
        s_prePauseGroupPitch = groupPitch(engine);
        s_inPauseGame = true;
        PlayLayer::pauseGame(unfocused);
        s_inPauseGame = prevInPause;
        s_prePauseGroupPitch = prevPitch;
        writeLog();
    }

    // Kick off and wait out pause-resume seeks during GD's 2-frame m_resumeTimer wait (where dt is zeroed)
    // so the first moving frame never stalls.
    void resume() {
        PlayLayer::resume();
        if (!s_pausedStateValid || s_seeked) return;
        if (m_resumeTimer <= 0 || m_playerDied) {
            clearPauseState();
            return;
        }
        if (!s_pausedFixed) return;
        auto engine = FMODAudioEngine::sharedEngine();
        if (!engine) return;
        for (auto& sc : s_pausedChannels) {
            if (engine->getActiveMusicChannel(sc.musicID) == sc.channel) {
                // On transient setPosition failure, leave seekIssued false so resumeAudio retries 2 frames later.
                if (!sc.seekIssued) (void)issuePauseSeek(sc, kLead);
            }
            else {
                sc.channel = nullptr;
            }
        }
        waitPausedSeeksReady(s_pausedChannels, 0.025);
    }

    void onQuit() {
        finishAttempt(this);
        finishTriggerMeasures(this);
        s_pending.clear();
        s_pendingReady.clear();
        s_tracks.clear();
        clearPauseState();
        s_lastUpdateTime = 0;
        s_seeked = false;
        s_awaitingResume = false;
        s_resetResumed = false;
        if (auto engine = FMODAudioEngine::sharedEngine(); engine && engine->m_backgroundMusicChannel)
            engine->m_backgroundMusicChannel->setDelay(0, 0, false);   // leave the menu music alone
        PlayLayer::onQuit();
        writeLog();
    }
};
