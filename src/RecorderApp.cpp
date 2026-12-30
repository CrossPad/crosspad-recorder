/**
 * @file RecorderApp.cpp
 * @brief Recorder -- a take from the mics, the line-in or the pads, trimmed
 *        front and back to a loop.
 *
 *   top    back, the input (the two the Mixer's PAIR connects -- MIC, LINE
 *          1/2 or LINE 3/4 --, PADS, USB -- what the computer plays over USB
 *          audio --, PITCH; a click cycles), REC/STOP,
 *          the take's time, FILES (any WAV on the card, a folder at a time)
 *   song   SYNC: REC plays the open song from bar FROM and the take lines up
 *          with it -- its frame 0 is that bar, the codecs' delay taken off --
 *          so a verse is recorded over the beat; a song already playing is
 *          not restarted, the take goes in at its next bar line; sent here by
 *          Arrange, SYNC is on and FROM is where its playhead stood; the time is then the song's
 *          bar.beat. PRE counts one or two bars in first, on the metronome's
 *          click, and the time counts the beats down. -> ARR copies the loop between the markers into the
 *          song's clips and lays it on a track (a synced take at the bar it
 *          was sung on, the START marker's part of a bar kept as silence).
 *          CLIP EDIT on an Arrange audio block opens that block here: its
 *          WAV, the markers on the part of it the block plays; trimmed and
 *          put back, it takes the block's place, every frame where it was.
 *          NORM on such a block lands on its track at once: the block plays
 *          the normalized copy from then on. FX opens the effects window:
 *          PITCH (KEEP the length, or TAPE: varispeed), LOW and HIGH PASS,
 *          LISTEN, APPLY -- a copy of the take rendered with them, beside
 *          it, which a block then plays as it does NORM's.
 *   meter  left and right peaks of the input, always on
 *   wave   the take: the loop between the START and END markers lit, the
 *          rest dimmed, and the playhead while it is auditioned
 *   tools  START and END are turned: the first click moves the marker a
 *          column of the picture per detent, the second a millisecond with
 *          the picture zoomed in round it, the third is done. LOOP plays the
 *          marked loop round and round, BARS says what tempo it is as 1, 2,
 *          4 or 8 bars, SAVE writes the loop as a file of its own, SLICE
 *          takes it to the Slicer.
 *
 * Everything that touches the card or the codecs goes through
 * crosspad::ISampleTools; this file only asks and draws. The pads keep
 * playing the kit -- that is what PADS records.
 */

#include "crosspad-recorder/RecorderApp.hpp"
#include "crosspad-gui/design/cp_scale.h"
#include "crosspad-gui/design/cp_style.h"
#include "crosspad-gui/components/nav_group.h"

#if __has_include("pc_stubs/PcApp.hpp")
  #include "pc_stubs/PcApp.hpp"
#else
  #include "crosspad-gui/app/App.hpp"
#endif

#include "crosspad/app/AppRegistrar.hpp"
#include "crosspad/audio/IInputPairs.hpp"
#include "crosspad/instrument/IInstrumentHost.hpp"
#include "crosspad/instrument/InstrumentPadLogic.hpp"
#include "crosspad/instrument/InstrumentPlayState.hpp"
#include "crosspad/pad/PadManager.hpp"
#include "crosspad/platform/PlatformServices.hpp"
#include "crosspad/sampletools/ISampleTools.hpp"
#include "crosspad/settings/CrosspadSettings.hpp"
#include "crosspad/settings/ISettingsUI.hpp"
#include "crosspad/sampletools/SliceMath.hpp"
#include "crosspad-gui/components/mode_overlay.h"
#include "crosspad/song/ArrangeFocus.hpp"
#include "crosspad/song/ISongEngine.hpp"
#include "crosspad-gui/components/app_orchestrator.h"
#include "crosspad-gui/widgets/gui_helpers.h"
#include "crosspad-gui/components/encoder_accel.h"
#include "crosspad-gui/components/file_explorer.h"
#include "crosspad-gui/components/wave_shape.h"
#include "crosspad-gui/platform/IGuiPlatform.h"

#include "lvgl.h"

#include "InfoLine.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

constexpr uint16_t kCols       = 300;     // columns of the picture
constexpr uint32_t kTickMs     = 50;
constexpr uint32_t kZoomFrames = 12000;   // each side of a marker in fine mode, ~0.25 s
constexpr uint32_t kReloopMs   = 150;     // a marker still for this long restarts the loop
constexpr uint32_t kProgressMs = 300;     // a redraw this slow gets a progress bar; a new take gets one at once
constexpr float    kNormPeak   = 0.966f;  // NORM's loudest sample: -0.3 dB of full scale, as the Sampler's NORM

const lv_color_t kBg     = lv_color_hex(0x16181B);
const lv_color_t kPanel  = lv_color_hex(0x20242A);
const lv_color_t kText   = lv_color_hex(0xE8EAED);
const lv_color_t kDim    = lv_color_hex(0x7B828B);
const lv_color_t kInk    = lv_color_hex(0x16181B);
const lv_color_t kAccent = lv_color_hex(0xC6FF47);
const lv_color_t kRec    = lv_color_hex(0xFF5C5C);
const lv_color_t kAmber  = lv_color_hex(0xFFC857);
const lv_color_t kLoopBg = lv_color_hex(0x263019);
const lv_color_t kWave   = lv_color_hex(0x9FD63A);
const lv_color_t kWaveOff= lv_color_hex(0x4A515B);
const lv_color_t kHead   = lv_color_hex(0xFFFFFF);
const lv_color_t kStartC = lv_color_hex(0x4FE0B0);

/// How a marker is being turned.
enum class Edit : uint8_t { None, Coarse, Fine };

lv_obj_t* s_root = nullptr;
lv_obj_t* s_container = nullptr;       // what the Slicer is started in
lv_obj_t* s_wave = nullptr;
lv_obj_t* s_inBtn = nullptr;
lv_obj_t* s_recBtn = nullptr;
lv_obj_t* s_timeLabel = nullptr;
lv_obj_t* s_info = nullptr;
lv_obj_t* s_progress = nullptr;        // over the picture while it is being drawn
lv_obj_t* s_progressBar = nullptr;
lv_obj_t* s_progressLabel = nullptr;
lv_obj_t* s_meter[2] = {};
lv_obj_t* s_startBtn = nullptr;
lv_obj_t* s_endBtn = nullptr;
lv_obj_t* s_loopBtn = nullptr;
lv_obj_t* s_barsBtn = nullptr;
lv_obj_t* s_overlay = nullptr;
lv_timer_t* s_timer = nullptr;
lv_obj_t* s_syncBtn = nullptr;
lv_obj_t* s_preBtn = nullptr;
lv_obj_t* s_fromBtn = nullptr;
lv_obj_t* s_songLabel = nullptr;
lv_obj_t* s_trackBtn = nullptr;        // in the To Arrange window
lv_obj_t* s_barBtn = nullptr;
lv_obj_t* s_arrInfo = nullptr;
lv_obj_t* s_setInfo = nullptr;         // the Settings window answers here, not behind itself
lv_obj_t* s_explorer = nullptr;        // FILES, while it is up

std::string s_file;                    // the take on screen
uint32_t s_frames = 0;
uint32_t s_rate = 48000;
uint32_t s_start = 0, s_end = 0;       // the loop
crosspad::WaveOverview s_ov;           // the picture drawn
crosspad_gui::WaveShape s_shape;       // and as a larger display draws it
bool     s_ovPending = false;
uint32_t s_ovAskedAt = 0;
bool     s_viewWanted = false;         // a picture asked for while a job ran
uint32_t s_wantA = 0, s_wantB = 0;
uint32_t s_viewA = 0, s_viewB = 0;     // the part of the take last asked for (0, 0 = all of it)
bool     s_loading = false;            // markers go to the ends when the picture comes
std::string s_loadError;               // why the take could not be read (16-bit PCM WAV only)
Edit     s_editStart = Edit::None, s_editEnd = Edit::None;
uint8_t  s_bars = 1;
bool     s_looping = false;
bool     s_reloop = false;
uint32_t s_movedAt = 0;
bool     s_wasRecording = false;
int32_t  s_headX = -1;                 // playhead column as drawn, -1 = none
bool     s_savePending = false;
bool     s_normPending = false;
bool     s_fxPending = false;
float    s_level[2] = {};

/* FX: what the next APPLY renders into a copy of the take, and what the last
 * one rendered (TAPE moves the markers by its ratio). Neutral again after an
 * APPLY -- the copy has it, and a second APPLY would put it on twice. The
 * cutoffs are steps of kFxCutoffs: LOW PASS off past the top, HIGH PASS off
 * below the bottom. */
crosspad::SampleFx s_fx;
crosspad::SampleFx s_fxApplied;
int      s_lpStep = crosspad::kFxCutoffCount;
int      s_hpStep = -1;
lv_obj_t* s_fxPitchBtn = nullptr;      // in the FX window
lv_obj_t* s_fxModeBtn = nullptr;
lv_obj_t* s_fxLpBtn = nullptr;
lv_obj_t* s_fxHpBtn = nullptr;
lv_obj_t* s_fxNote = nullptr;
lv_obj_t* s_fxInfo = nullptr;

/* Where the markers land on a new take. Persisted, not kept in this file: a
 * player ticks it once and expects every take after it to arrive trimmed, a
 * reboot included (CrosspadSettings::recorderAutoTrim). */
bool auto_trim_on()
{
    auto* cfg = crosspad::CrosspadSettings::getInstance();
    return cfg && cfg->recorderAutoTrim;
}

void auto_trim_set(bool on)
{
    auto* cfg = crosspad::CrosspadSettings::getInstance();
    if (!cfg || cfg->recorderAutoTrim == on) return;
    cfg->recorderAutoTrim = on;
    /* Written now rather than when the screen closes: the board can be
     * switched off from the transport at any time. */
    if (auto* ui = crosspad::getSettingsUI()) ui->saveSettings();
}

/* With the song: kept while the board runs, as the Sequencer keeps its tempo. */
bool     s_sync = false;               // REC plays the song and the take lines up with it
uint32_t s_from = 0;                   // the bar it plays from, 0-based
bool     s_fromTouched = false;        // until turned, FROM follows the song's loop region
uint8_t  s_preBars = 0;                // count-in before a take with the song: 0, 1 or 2 bars
bool     s_takeWithSong = false;       // the take on screen: its frame s_takeOrigin is bar s_takeFrom
uint32_t s_takeFrom = 0;
uint32_t s_takeOrigin = 0;             // 0 for a take; an Arrange block's offset into its file
/* An Arrange block opened by CLIP EDIT: where the markers go once the picture
 * comes (the part the block plays, 0 = to the file's end), and which block it
 * is, so PUT can take it out before its trimmed copy goes in. */
bool     s_block = false;
uint32_t s_blockA = 0, s_blockB = 0;
crosspad::SongClip s_blockClip;
uint8_t  s_blockTrack = 0;
uint8_t  s_arrTrack = 0;               // To Arrange: where the loop goes
uint32_t s_arrBar = 0;
uint32_t s_arrLead = 0;                // silence before it, the START marker's part of a bar
bool     s_importPending = false;

lv_group_t* s_encGroup = nullptr;
lv_group_t* s_overlayGroup = nullptr;

crosspad::ISampleTools* tools() { return crosspad::getPlatformServices().sampleTools; }
crosspad::ISongEngine* songs() { return crosspad::getPlatformServices().songEngine; }

/// The open song, as far as this screen needs it.
struct SongView {
    bool        open = false;
    std::string name;
    int         bpm = 0;
    uint8_t     beatsPerBar = 4;
    uint32_t    end = 0;               // bars it plays over, region included; 0 = nothing to play
    uint32_t    regionStart = 0;
    bool        region = false;
    uint32_t    spBar = 0;             // at the take's rate
};

SongView song_view()
{
    SongView v;
    auto* se = songs();
    if (!se) return v;
    std::lock_guard<std::recursive_mutex> l(se->songMutex());
    const crosspad::AudioSong& s = se->song();      // the first look opens the last project
    v.open = se->openState() == crosspad::SongOpState::Ready;
    v.name = s.name;
    v.bpm = (int)lroundf(s.bpm > 0.0f ? s.bpm : crosspad::AudioSong::kDefaultBpm);
    v.beatsPerBar = s.beatsPerBar;
    v.region = s.hasRegion();
    v.regionStart = s.loopStart;
    v.end = std::max(s.playEnd(), v.region ? s.loopEnd : 0u);
    v.spBar = s.samplesPerBar(s_rate);
    return v;
}

std::string base_of(const std::string& p)
{
    const size_t s = p.find_last_of('/');
    return s == std::string::npos ? p : p.substr(s + 1);
}

void set_text(lv_obj_t* l, const char* t)
{
    if (l && std::strcmp(lv_label_get_text(l), t) != 0) lv_label_set_text(l, t);
}

namespace info = recorder_info;   // the info line's sentences (InfoLine.hpp), each measured by the host test

/// The info line says @p line, the "{}" in it being @p name -- shortened in
/// its middle when the line has no room for all of it.
void say_named(const char* line, const std::string& name)
{
    if (!s_info) return;
    const int32_t w = cp_unscale(lv_obj_get_content_width(s_info));   // 0 until the screen is laid out
    set_text(s_info, info::with_name(line, name, w > 0 ? w : info::kWidth).c_str());
}

/// The info line says what went wrong: @p what, then the engine's own @p reason.
void say_reason(const char* what, const std::string& reason)
{
    set_text(s_info, (std::string(what) + reason).c_str());
}

void set_bg(lv_obj_t* o, lv_color_t c)
{
    if (o && !lv_color_eq(lv_obj_get_style_bg_color(o, LV_PART_MAIN), c)) lv_obj_set_style_bg_color(o, c, 0);
}

// ── the picture ────────────────────────────────────────────────────────────

/// Columns to ask a picture for: kCols, or on a display finer than the
/// CrossPad's one per pixel of the box it is drawn in.
uint16_t view_cols()
{
    if (cp_ui_scale() <= 1.0f || !s_wave) return kCols;
    lv_obj_update_layout(s_wave);
    const int32_t w = lv_obj_get_content_width(s_wave);
    return w > 0 ? (uint16_t)std::min<int32_t>(w, 4096) : kCols;
}

void request_view(uint32_t a, uint32_t b)
{
    auto* st = tools();
    if (!st || s_file.empty()) return;
    s_viewA = a;
    s_viewB = b;
    if (st->requestOverview(s_file, a, b, view_cols())) {
        s_ovPending = true;
        s_ovAskedAt = lv_tick_get();
        s_viewWanted = false;
    } else {
        s_viewWanted = true;           // a job is running; asked again from the timer
        s_wantA = a;
        s_wantB = b;
    }
}

void load_file(const std::string& path)
{
    auto* st = tools();
    if (st) st->stopPreview();
    s_looping = false;
    s_file = path;
    s_frames = 0;
    s_start = s_end = 0;
    s_ov = crosspad::WaveOverview{};
    s_loading = true;
    s_loadError.clear();
    s_editStart = s_editEnd = Edit::None;
    request_view(0, 0);
    if (s_wave) lv_obj_invalidate(s_wave);
}

/// Put the markers where the take sounds. Reads the envelope that came with
/// the picture, so it costs no card: the whole take is one overview, and its
/// hop is ~5 ms, which is the accuracy a transient is found to before the
/// guard either side is added.
bool apply_auto_trim()
{
    if (!s_frames || s_ov.envelope.empty()) return false;
    const crosspad::SliceMath::TrimPoints t =
        crosspad::SliceMath::autoTrim(s_ov.envelope, s_ov.hop, s_ov.start, s_frames, s_rate);
    s_start = t.start;
    s_end   = t.end;
    return t.start != 0 || t.end != s_frames;
}

void fill(lv_layer_t* layer, int32_t x1, int32_t y1, int32_t x2, int32_t y2, lv_color_t c)
{
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = c;
    d.bg_opa = LV_OPA_COVER;
    lv_area_t a = {x1, y1, x2, y2};
    lv_draw_rect(layer, &d, &a);
}

void wave_draw_cb(lv_event_t* e)
{
    lv_layer_t* layer = lv_event_get_layer(e);
    lv_obj_t* obj = static_cast<lv_obj_t*>(lv_event_get_target(e));
    if (!layer || s_ov.lo.empty() || s_ov.end <= s_ov.start) return;
    lv_area_t box;
    lv_obj_get_content_coords(obj, &box);
    const int32_t w = lv_area_get_width(&box);
    const int32_t h = lv_area_get_height(&box);
    const int32_t mid = box.y1 + h / 2;
    const uint32_t a = s_ov.start, len = s_ov.end - s_ov.start;
    auto xOf = [&](uint32_t f) -> int32_t {
        if (f <= a) return box.x1;
        if (f >= s_ov.end) return box.x2;
        return box.x1 + (int32_t)((uint64_t)(f - a) * w / len);
    };
    /* The loop lit, what is outside it dimmed. */
    const int32_t ls = xOf(s_start), le = xOf(s_end);
    if (le > ls) fill(layer, ls, box.y1, le, box.y2, kLoopBg);
    const size_t cols = s_ov.lo.size();
    if (cp_ui_scale() > 1.0f && s_ov.hi16.size() == cols && s_ov.lo16.size() == cols) {
        s_shape.set(box, s_ov.lo16, s_ov.hi16);
        s_shape.draw(layer, box.x1, box.x2, kWaveOff);
        if (s_end > a && s_start < s_ov.end) s_shape.draw(layer, ls, le, kWave);
    } else for (size_t c = 0; c < cols; ++c) {
        const int32_t x = box.x1 + (int32_t)(c * w / cols);
        const uint32_t f = a + (uint32_t)((uint64_t)c * len / cols);
        const int32_t y1 = mid - (int32_t)s_ov.hi[c] * (h / 2) / 128;
        const int32_t y2 = mid - (int32_t)s_ov.lo[c] * (h / 2) / 128;
        fill(layer, x, std::min(y1, y2), x, std::max(y1, y2), f >= s_start && f < s_end ? kWave : kWaveOff);
    }
    if (s_start >= a && s_start <= s_ov.end) fill(layer, ls, box.y1, ls + 1, box.y2, kStartC);
    if (s_end >= a && s_end <= s_ov.end) fill(layer, le - 1, box.y1, le, box.y2, kRec);
    if (s_headX >= 0) fill(layer, s_headX, box.y1, s_headX, box.y2, kHead);
}

/// The playhead's screen x in the picture, -1 when nothing plays or it is
/// off the picture. Only its old and new columns are redrawn while it
/// moves: the whole picture every tick kept the LVGL task busy enough to
/// starve everything below it on its core.
int32_t head_x()
{
    auto* st = tools();
    if (!st || !s_wave || !st->previewing() || s_ov.end <= s_ov.start) return -1;
    const uint32_t p = st->previewFrame();
    if (p < s_ov.start || p > s_ov.end) return -1;
    lv_area_t box;
    lv_obj_get_content_coords(s_wave, &box);
    return box.x1 + (int32_t)((uint64_t)(p - s_ov.start) * lv_area_get_width(&box) / (s_ov.end - s_ov.start));
}


void move_head()
{
    const int32_t x = head_x();
    if (x == s_headX || !s_wave) return;
    lv_area_t box;
    lv_obj_get_content_coords(s_wave, &box);
    for (int32_t at : {s_headX, x}) {
        if (at < 0) continue;
        lv_area_t a = {at - 1, box.y1, at + 1, box.y2};
        lv_obj_invalidate_area(s_wave, &a);
    }
    s_headX = x;
}

// ── what the screen says ───────────────────────────────────────────────────

void show_info()
{
    if (!s_info) return;
    char buf[112];
    if (s_file.empty()) {
        set_text(s_info, info::kPick);
    } else if (!s_loadError.empty()) {
        const bool unreadable = s_loadError.rfind("cannot read", 0) == 0;
        if (unreadable) say_named(info::kNotOpenedWav, s_loadError);
        else say_reason(info::kNotOpened, s_loadError);
    } else if (!s_frames) {
        say_named(info::kReading, base_of(s_file));
    } else {
        const uint32_t loop = s_end > s_start ? s_end - s_start : 0;
        const float bpm = crosspad::SliceMath::bpmOf(loop, s_rate, s_bars);
        if (s_block) {
            std::snprintf(buf, sizeof(buf), info::kBlock, (unsigned)(s_blockTrack + 1),
                          (unsigned)(s_blockClip.bar + 1), (double)loop / s_rate);
        } else if (s_takeWithSong) {
            std::snprintf(buf, sizeof(buf), info::kTakeWithSong, (double)s_frames / s_rate,
                          (unsigned)(s_takeFrom + 1), (double)loop / s_rate);
        } else {
            std::snprintf(buf, sizeof(buf), info::kTake, (double)s_frames / s_rate, (double)loop / s_rate,
                          (double)bpm, (unsigned)s_bars, s_bars > 1 ? "s" : "");
        }
        say_named(buf, base_of(s_file));
    }
}

/// A take of minutes is seconds of card to draw: the picture says how far it
/// is. A new take shows it at once, a redraw only if it is slow.
void show_progress(crosspad::ISampleTools* st)
{
    if (!s_progress) return;
    const bool waiting = s_ovPending || s_viewWanted;
    if (!waiting || !(s_loading || lv_tick_elaps(s_ovAskedAt) >= kProgressMs)) {
        if (!lv_obj_has_flag(s_progress, LV_OBJ_FLAG_HIDDEN)) lv_obj_add_flag(s_progress, LV_OBJ_FLAG_HIDDEN);
        return;
    }
    const uint32_t pct = s_ovPending && st->job() == crosspad::ToolJob::Busy ? st->jobProgress() : 0;
    if (lv_bar_get_value(s_progressBar) != (int32_t)pct) lv_bar_set_value(s_progressBar, (int32_t)pct, LV_ANIM_OFF);
    char buf[32];
    std::snprintf(buf, sizeof(buf), "Drawing the take ... %u%%", (unsigned)pct);
    set_text(s_progressLabel, buf);
    if (lv_obj_has_flag(s_progress, LV_OBJ_FLAG_HIDDEN)) lv_obj_remove_flag(s_progress, LV_OBJ_FLAG_HIDDEN);
}

void show_marker_labels()
{
    auto label = [](lv_obj_t* b, const char* name, Edit e) {
        if (!b) return;
        char buf[16];
        if (e == Edit::None) std::snprintf(buf, sizeof(buf), "%s", name);
        else std::snprintf(buf, sizeof(buf), "%c %s", name[0], e == Edit::Coarse ? "<>" : "fine");
        set_text(lv_obj_get_child(b, 0), buf);
    };
    label(s_startBtn, "START", s_editStart);
    label(s_endBtn, "END", s_editEnd);
}

/// What a take records, as the button says it: the two converters by the
/// input the Mixer's PAIR puts on each ("MIC", "LINE 1/2", "LINE 3/4").
const char* input_label(crosspad::RecInput in)
{
    static const char* const kInputs[] = {"MIC", "LINE", "PADS", "USB", "PITCH"};
    if (in == crosspad::RecInput::Mic || in == crosspad::RecInput::Line) {
        auto* p = crosspad::getPlatformServices().inputPairs;
        const char* name = p ? p->inputOn(in == crosspad::RecInput::Mic ? 0 : 1) : nullptr;
        if (name) {
            static char buf[2][12];
            char* b = buf[in == crosspad::RecInput::Mic ? 0 : 1];
            size_t i = 0;
            for (; name[i] && i + 1 < sizeof(buf[0]); ++i) b[i] = (char)std::toupper((unsigned char)name[i]);
            b[i] = 0;
            return b;
        }
    }
    return kInputs[(int)in];
}

void show_transport()
{
    auto* st = tools();
    if (!st) return;
    const crosspad::RecStatus rs = st->recStatus();
    set_text(lv_obj_get_child(s_recBtn, 0), rs.recording ? LV_SYMBOL_STOP " STOP" : "REC");
    set_bg(s_recBtn, rs.recording ? kRec : kPanel);
    set_text(lv_obj_get_child(s_inBtn, 0), input_label(st->input()));
    set_bg(s_loopBtn, s_looping ? kAccent : kPanel);
    cp_style_color(lv_obj_get_child(s_loopBtn, 0), LV_STYLE_TEXT_COLOR, s_looping ? kInk : kText);
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%ub", (unsigned)s_bars);
    set_text(lv_obj_get_child(s_barsBtn, 0), buf);
    set_bg(s_syncBtn, s_sync ? kAccent : kPanel);
    cp_style_color(lv_obj_get_child(s_syncBtn, 0), LV_STYLE_TEXT_COLOR, s_sync ? kInk : kText);
    std::snprintf(buf, sizeof(buf), "FROM %u", (unsigned)(s_from + 1));
    set_text(lv_obj_get_child(s_fromBtn, 0), buf);
    if (s_preBars) std::snprintf(buf, sizeof(buf), "PRE %u", (unsigned)s_preBars);
    else           std::snprintf(buf, sizeof(buf), "PRE");
    set_text(lv_obj_get_child(s_preBtn, 0), buf);
    set_bg(s_preBtn, s_preBars ? kAccent : kPanel);
    cp_style_color(lv_obj_get_child(s_preBtn, 0), LV_STYLE_TEXT_COLOR, s_preBars ? kInk : kText);
}

/// The song row: which song SYNC plays, at what tempo, how long.
void show_song()
{
    if (!s_songLabel) return;
    const SongView v = song_view();
    char buf[64];
    if (!songs())      std::snprintf(buf, sizeof(buf), "no songs on this board");
    else if (!v.open)  std::snprintf(buf, sizeof(buf), "opening the song ...");
    else if (!v.end)   std::snprintf(buf, sizeof(buf), "%s: empty", v.name.c_str());
    else               std::snprintf(buf, sizeof(buf), "%s  %d BPM", v.name.c_str(), v.bpm);
    set_text(s_songLabel, buf);
    /* FROM follows the loop region until it is turned by hand. */
    if (!s_fromTouched && v.open) s_from = v.region ? v.regionStart : 0;
    if (v.end && s_from >= v.end) s_from = v.end - 1;
}

/// A number turned with the encoder: a click (or a tap) to turn it, another
/// to leave. Returns the step a turn asks for, 0 for anything else.
int number_step(lv_event_t* e)
{
    lv_obj_t* b = static_cast<lv_obj_t*>(lv_event_get_current_target(e));
    lv_group_t* g = b ? lv_obj_get_group(b) : nullptr;
    if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
        if (g) {
            const bool editing = lv_group_get_editing(g) && lv_group_get_focused(g) == b;
            lv_group_focus_obj(b);
            lv_group_set_editing(g, !editing);
        }
        return 0;
    }
    const uint32_t key = lv_event_get_key(e);
    return key == LV_KEY_RIGHT || key == LV_KEY_UP ? 1 : (key == LV_KEY_LEFT || key == LV_KEY_DOWN ? -1 : 0);
}

// ── markers ────────────────────────────────────────────────────────────────

/// A marker moved: the picture follows it in fine mode, and a loop that is
/// playing is restarted once the marker has stopped moving.
void marker_moved(uint32_t at, Edit e)
{
    if (e == Edit::Fine && (at < s_ov.start + kZoomFrames / 4 || at > s_ov.end - kZoomFrames / 4)) {
        request_view(at > kZoomFrames ? at - kZoomFrames : 0, std::min(s_frames, at + kZoomFrames));
    }
    s_reloop = s_looping;
    s_movedAt = lv_tick_get();
    show_info();
    if (s_wave) lv_obj_invalidate(s_wave);
}

void marker_cb(lv_event_t* e)
{
    const bool isStart = lv_event_get_user_data(e) != nullptr;
    Edit& edit = isStart ? s_editStart : s_editEnd;
    uint32_t& m = isStart ? s_start : s_end;
    lv_obj_t* b = static_cast<lv_obj_t*>(lv_event_get_current_target(e));
    lv_group_t* g = lv_obj_get_group(b);
    const lv_event_code_t code = lv_event_get_code(e);
    if (!s_frames) return;
    if (code == LV_EVENT_FOCUSED) {
        /* The encoder's first click puts the button in edit mode; LVGL says
         * so with FOCUSED, not CLICKED. */
        const bool editing = g && lv_group_get_editing(g);
        if (editing && edit == Edit::None) edit = Edit::Coarse;
        else if (!editing && edit != Edit::None) {
            if (edit == Edit::Fine) request_view(0, 0);
            edit = Edit::None;
        }
        show_marker_labels();
        return;
    }
    if (code == LV_EVENT_CLICKED) {
        if (edit == Edit::Coarse) {
            edit = Edit::Fine;
            request_view(m > kZoomFrames ? m - kZoomFrames : 0, std::min(s_frames, m + kZoomFrames));
            if (g) lv_group_set_editing(g, true);
        } else if (edit == Edit::Fine) {
            edit = Edit::None;
            request_view(0, 0);
            if (g) lv_group_set_editing(g, false);
        } else {
            edit = Edit::Coarse;       // a tap: turn it with the encoder now
            if (g) { lv_group_focus_obj(b); lv_group_set_editing(g, true); }
        }
        show_marker_labels();
        return;
    }
    const uint32_t key = lv_event_get_key(e);
    const int dir = key == LV_KEY_RIGHT || key == LV_KEY_UP ? 1 : (key == LV_KEY_LEFT || key == LV_KEY_DOWN ? -1 : 0);
    if (!dir || edit == Edit::None) return;
    const uint32_t viewLen = s_ov.end > s_ov.start ? s_ov.end - s_ov.start : s_frames;
    const uint32_t step = edit == Edit::Coarse ? std::max<uint32_t>(1, viewLen / kCols)
                                               : std::max<uint32_t>(1, s_rate / 1000);
    int64_t v = (int64_t)m + (int64_t)dir * step;
    const int64_t lo = isStart ? 0 : (int64_t)s_start + 1;
    const int64_t hi = isStart ? (int64_t)s_end - 1 : (int64_t)s_frames;
    v = std::max(lo, std::min(hi, v));
    m = (uint32_t)v;
    marker_moved(m, edit);
}

// ── actions ────────────────────────────────────────────────────────────────

void back_cb(lv_event_t* e)
{
    auto* app = static_cast<App*>(lv_event_get_user_data(e));
    if (app) app->destroyAppAsync();
}

crosspad::IInstrumentHost* inst_host() { return crosspad::getPlatformServices().instrumentHost; }

/* PITCH: the pads play the instrument Pitch Play has, and the take is that,
 * digital, off the same bus PADS records. There is no instrument picker here
 * on purpose -- one place sets the instrument and the key it is played in,
 * and that place is Pitch Play (core's InstrumentPlayState). This borrows the
 * engine for whatever is set there and gives it back on the way out. */
bool s_pitchHeld = false;          ///< this app took the engine and owes it back
bool s_pitchReady = false;         ///< the bank is installed and the pads sound
bool s_padsHeld = false;           ///< the pad logic is pushed

/* The pads making the notes is core's behaviour, the same object the
 * Sequencer pushes for its own instrument source: one place decides what a
 * pad plays, and it is InstrumentPlayState. */
constexpr const char* kPitchPadLogic = "RecPitch";
std::shared_ptr<crosspad::InstrumentPadLogic> s_pitchPadLogic;

void pitch_drop_pads()
{
    if (!s_padsHeld) return;
    crosspad::getPadManager().popPadLogic();
    s_padsHeld = false;
}

/// Before Ready, so a hit in the gap is silent rather than a kit pad into a
/// take that is meant to be the instrument.
void pitch_take_pads()
{
    if (s_padsHeld) return;
    auto& pm = crosspad::getPadManager();
    if (!s_pitchPadLogic) {
        s_pitchPadLogic = std::make_shared<crosspad::InstrumentPadLogic>();
        pm.registerPadLogic(kPitchPadLogic, s_pitchPadLogic);
    }
    pm.pushPadLogic(kPitchPadLogic);
    s_padsHeld = true;
}

void pitch_release()
{
    pitch_drop_pads();
    if (s_pitchPadLogic) s_pitchPadLogic->setReady(false);
    s_pitchReady = false;
    if (!s_pitchHeld) return;
    s_pitchHeld = false;
    if (auto* h = inst_host()) h->release();   // the current kit loads again
}

void pitch_take()
{
    auto* h = inst_host();
    const auto& ps = crosspad::instrumentPlayState();
    if (!h) { set_text(s_info, info::kNoInstruments); return; }
    if (ps.instrumentPath.empty()) {
        set_text(s_info, info::kPitchNeedsOne);
        return;
    }
    if (!h->requestOpen(ps.instrumentPath)) { set_text(s_info, info::kEngineBusy); return; }
    s_pitchHeld = true;
    s_pitchReady = false;
    pitch_take_pads();
    say_named(info::kLoadingInst, ps.instrumentName);
}

/// From the app tick: the load runs on the host's worker, so the pads are
/// opened only once it reports the bank is playing.
void pitch_poll()
{
    if (!s_pitchHeld) return;
    auto* h = inst_host();
    if (!h) return;
    /* Pitch Play may have been opened and the key changed while this app sat
     * behind it; the pads read the map live, so only the gate is polled. */
    switch (h->state()) {
    case crosspad::IInstrumentHost::State::Ready:
        if (!s_pitchReady) {
            s_pitchReady = true;
            if (s_pitchPadLogic) s_pitchPadLogic->setReady(true);
            const std::string msg = h->message();
            set_text(s_info, msg.empty() ? info::kPadsPlayIt : msg.c_str());
        }
        break;
    case crosspad::IInstrumentHost::State::Failed: {
        const std::string why = h->message();
        pitch_release();
        set_text(s_info, why.empty() ? info::kInstrumentFail : why.c_str());
        break;
    }
    default:
        break;
    }
}

void select_input(int next)
{
    auto* st = tools();
    if (!st) return;
    const int cur  = (int)st->input();
    if (cur == (int)crosspad::RecInput::Pitch) pitch_release();
    st->selectInput((crosspad::RecInput)next);
    if (next == (int)crosspad::RecInput::Pitch) {
        pitch_take();                 // says itself why, when it cannot
    } else if (!st->inputAvailable((crosspad::RecInput)next)) {
        set_text(s_info, info::kUsbNeedsAudio);
    }
    show_transport();
}

void input_cb(lv_event_t*)
{
    if (auto* st = tools()) select_input(((int)st->input() + 1) % 5);
}

/// With SYNC, the song plays from FROM and the take starts with it -- or,
/// with the song already playing (the transport bar's PLAY), goes in at its
/// next bar line; STOP stops both.
void rec_cb(lv_event_t*)
{
    auto* st = tools();
    if (!st) return;
    if (st->recStatus().recording) {
        st->stopRecording();
    } else if (s_sync) {
        const SongView v = song_view();
        if (!v.open)      set_text(s_info, info::kSongNotOpen);
        else if (!v.end)  set_text(s_info, info::kSongEmpty);
        else {
            st->stopPreview();
            s_looping = false;
            const uint8_t beats = (uint8_t)(s_preBars * v.beatsPerBar);
            if (!st->startRecordingWithSong(std::min(s_from, v.end - 1), beats)) set_text(s_info, info::kCannotRecord);
        }
    } else {
        st->stopPreview();
        s_looping = false;
        if (!st->startRecording() && s_info) set_text(s_info, info::kCannotRecord);
    }
    show_transport();
}

void sync_cb(lv_event_t*)
{
    auto* st = tools();
    if (st && st->recStatus().recording) return;
    s_sync = !s_sync;
    show_song();
    show_transport();
}

/// Count-in before a take with the song: off, a bar, two bars.
void pre_cb(lv_event_t*)
{
    s_preBars = (uint8_t)((s_preBars + 1) % 3);
    if (s_preBars && !s_sync && s_info) set_text(s_info, info::kPreNeedsSync);
    show_transport();
}

void from_cb(lv_event_t* e)
{
    const int step = number_step(e);
    if (!step) return;
    const SongView v = song_view();
    const int64_t hi = v.end ? (int64_t)v.end - 1 : 0;
    s_from = (uint32_t)std::max<int64_t>(0, std::min<int64_t>(hi, (int64_t)s_from + step));
    s_fromTouched = true;
    show_transport();
}

void loop_cb(lv_event_t*)
{
    auto* st = tools();
    if (!st || !s_frames) return;
    if (s_looping) { st->stopPreview(); s_looping = false; }
    else           s_looping = st->preview(s_file, s_start, s_end, true);
    show_transport();
}

void bars_cb(lv_event_t*)
{
    s_bars = s_bars >= 8 ? 1 : s_bars * 2;
    show_transport();
    show_info();
}

void save_cb(lv_event_t*)
{
    auto* st = tools();
    if (!st || !s_frames) return;
    if (st->requestSaveRegion(s_file, s_start, s_end)) {
        s_savePending = true;
        set_text(s_info, info::kSavingLoop);
    }
}

/// Where NORM writes @p path's copy: beside it, "<name>_norm.wav".
std::string normalized_path(const std::string& path)
{
    const size_t dot = path.rfind('.');
    const size_t slash = path.rfind('/');
    const std::string stem = dot != std::string::npos && (slash == std::string::npos || dot > slash)
                                 ? path.substr(0, dot) : path;
    return stem + "_norm.wav";
}

/// Where a copy made of the take on screen goes, @p beside being the place
/// next to it. An Arrange block's copy goes in the song's clips folder
/// itself: the block's file may be in one the song keeps for itself -- a
/// bounced track plays its renders from clips/.freeze, which the next freeze
/// clears of what it did not make -- and a block names its file from clips/.
std::string copy_path(const std::string& beside)
{
    auto* se = songs();
    if (!s_block || !se) return beside;
    std::lock_guard<std::recursive_mutex> l(se->songMutex());
    return se->song().clipPath(base_of(beside));
}

/// An Arrange block opened here plays @p path from now on: what is done to
/// it here -- NORM, FX -- lands on its track at once, not only on this
/// screen. The copy is beside the block's file, so in the song's clips. One
/// as long as the file keeps the block's bar and the part of the file it
/// plays; one played at @p ratio (FX's TAPE: @p ratio file frames a frame of
/// the copy) has that part at the same ratio, and the block as many bars as
/// it now lasts, up to the next block. A commit, so Arrange's undo brings the
/// old file back.
bool block_takes_file(const std::string& path, double ratio = 1.0)
{
    auto* se = songs();
    if (!se) return false;
    bool found = false;
    {
        std::lock_guard<std::recursive_mutex> l(se->songMutex());
        crosspad::AudioSong& song = se->song();
        auto& cs = song.tracks[s_blockTrack].clips;
        for (size_t i = 0; i < cs.size(); ++i) {
            auto& c = cs[i];
            if (c.bar != s_blockClip.bar || c.file != s_blockClip.file || c.offset != s_blockClip.offset) continue;
            c.file = base_of(path);
            if (ratio != 1.0) {
                c.offset = (uint32_t)((double)c.offset / ratio);
                if (c.frames) c.frames = crosspad::SliceMath::pitchedFrames(c.frames, ratio);
                const uint32_t plays = c.frames ? c.frames : (s_frames > c.offset ? s_frames - c.offset : 0);
                const uint32_t spBar = song.samplesPerBar(s_rate);
                uint32_t bars = spBar ? std::max<uint32_t>(1, (plays + spBar - 1) / spBar) : c.bars;
                for (const auto& n : cs) {
                    if (n.bar > c.bar) bars = std::min(bars, n.bar - c.bar);
                }
                c.bars = (uint16_t)std::min<uint32_t>(bars, UINT16_MAX);
            }
            s_blockClip = c;
            found = true;
            break;
        }
    }
    if (found) se->commit();
    return found;
}

void fx_done(bool ok, const std::string& result);

/// NORM: the take brought up to -0.3 dB of full scale, as a copy beside it
/// -- the take itself is never written over. The copy is what is on screen
/// afterwards, with the markers where they were: the length is the same --
/// and, for a block Arrange opened here, what its track plays.
void norm_cb(lv_event_t*)
{
    auto* st = tools();
    if (!st || !s_frames || s_normPending) return;
    if (st->recStatus().recording) return;
    st->stopPreview();
    s_looping = false;
    show_transport();
    if (st->requestNormalized(s_file, copy_path(normalized_path(s_file)), kNormPeak)) {
        s_normPending = true;
        set_text(s_info, info::kNormalizing);
    } else {
        set_text(s_info, info::kNormBusy);
    }
}

/// The loop to the Slicer: handed over, then the Slicer opened in this
/// app's place -- on the next turn of the loop, since opening it destroys
/// this screen and its callback with it.
void slice_cb(lv_event_t*)
{
    auto* st = tools();
    if (!st || !s_frames) return;
    st->setHandoff(s_file, s_start, s_end);
    lv_async_call([](void*) {
        auto& orch = crosspad_gui::AppOrchestrator::getInstance();
        for (const auto& app : orch.getApps()) {
            if (app && std::strcmp(app->getName(), "Slicer") == 0) {
                crosspad_gui::AppOrchestrator::onAppSelected(app.get(), s_container);
                return;
            }
        }
    }, nullptr);
}

// ── the takes on the card ──────────────────────────────────────────────────

void close_overlay()
{
    if (!s_overlay) return;
    crosspad_gui::nav_group_close(s_overlayGroup);
    lv_obj_delete_async(s_overlay);
    s_overlay = nullptr;
    s_trackBtn = s_barBtn = s_arrInfo = s_setInfo = nullptr;
    s_fxPitchBtn = s_fxModeBtn = s_fxLpBtn = s_fxHpBtn = s_fxNote = s_fxInfo = nullptr;
}

/* The card, a folder at a time, in crosspad-gui's file explorer -- the one
 * every app picks a file with: FILES opens the recordings, then the folder it
 * was left in (rememberAs). Its paths are the card's own ("/crosspad/...");
 * the tools read the platform's (storagePath()). */
constexpr const char* kRecordings = "/crosspad/recordings";   // ISampleToolsPlatform: where takes go

void picked_cb(lv_event_t* e)
{
    lv_obj_delete_async(lv_obj_get_parent(static_cast<lv_obj_t*>(lv_event_get_target(e))));
    const crosspad_gui::FileItem f = GetCurrentFile();
    if (f.path.empty() || f.isFolder) return;      // Close: nothing picked
    s_takeWithSong = false;            // a file off the card is not known to line up with anything
    s_takeOrigin = 0;
    s_block = false;
    load_file(crosspad_gui::getGuiPlatform().storagePath(f.path));
    show_info();
}

/// Focus as a frame inside the button: the theme's ring stands 4 px out of it,
/// and the rows these buttons fill cut it to brackets.
void focus_frame(lv_obj_t* b)
{
    crosspad_gui::nav_focus_ring(b, kHead);
}

lv_obj_t* overlay_item(const char* text, lv_event_cb_t cb, void* ud)
{
    lv_obj_t* b = lv_button_create(s_overlay);
    lv_obj_set_size(b, LV_PCT(100), CP_S(24));
    lv_obj_set_style_radius(b, CP_S(6), 0);
    lv_obj_set_style_shadow_width(b, 0, 0);
    lv_obj_set_style_bg_color(b, kPanel, 0);
    focus_frame(b);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, ud);
    lv_obj_t* l = lv_label_create(b);
    lv_obj_set_style_text_color(l, kText, 0);
    lv_label_set_long_mode(l, LV_LABEL_LONG_DOT);
    lv_obj_set_width(l, LV_PCT(100));
    lv_label_set_text(l, text);
    lv_obj_center(l);
    if (s_overlayGroup) lv_group_add_obj(s_overlayGroup, b);
    return b;
}

/// A dim line of help in an overlay. It wraps at the window's width: a label
/// with no width is as wide as its longest line and runs off the screen.
void overlay_note(const char* text, const lv_font_t* font = nullptr)
{
    lv_obj_t* l = lv_label_create(s_overlay);
    if (font) lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, kDim, 0);
    lv_obj_set_width(l, LV_PCT(100));
    lv_label_set_long_mode(l, LV_LABEL_LONG_WRAP);
    lv_label_set_text(l, text);
}

void files_cb(lv_event_t*)
{
    if (s_overlay) return;
    s_explorer = lv_CreateFileExplorer(s_root, FILTER_AUDIO, kRecordings, picked_cb, nullptr, "recorder");
    if (s_explorer) lv_obj_add_event_cb(s_explorer, [](lv_event_t* e) {
        if (lv_event_get_target(e) == s_explorer) s_explorer = nullptr;
    }, LV_EVENT_DELETE, nullptr);
}

bool back_handler(lv_obj_t*)
{
    if (s_overlay) { close_overlay(); return true; }
    if (s_editStart != Edit::None || s_editEnd != Edit::None) {
        if (s_encGroup) lv_group_set_editing(s_encGroup, false);
        if (s_editStart == Edit::Fine || s_editEnd == Edit::Fine) request_view(0, 0);
        s_editStart = s_editEnd = Edit::None;
        show_marker_labels();
        return true;
    }
    return false;
}

// ── the timer ──────────────────────────────────────────────────────────────

void tick_cb(lv_timer_t*)
{
    pitch_poll();

    auto* st = tools();
    if (!st) return;
    /* The Mixer's PAIR can change what the converters hear meanwhile. */
    if (s_inBtn) set_text(lv_obj_get_child(s_inBtn, 0), input_label(st->input()));

    /* Meter: peaks, falling back slowly, as a desk's do. */
    float pk[2];
    st->peaks(pk[0], pk[1]);
    for (int c = 0; c < 2; ++c) {
        s_level[c] = std::max(pk[c], s_level[c] * 0.8f);
        const int32_t pct = std::min<int32_t>(100, (int32_t)(s_level[c] * 100.0f));
        if (s_meter[c]) {
            lv_bar_set_value(s_meter[c], pct, LV_ANIM_OFF);
            const lv_color_t col = pct > 95 ? kRec : (pct > 70 ? kAmber : kAccent);
            if (!lv_color_eq(lv_obj_get_style_bg_color(s_meter[c], LV_PART_INDICATOR), col)) {
                lv_obj_set_style_bg_color(s_meter[c], col, LV_PART_INDICATOR);
            }
        }
    }

    /* The take: its time while it runs, and it on screen when it ends. */
    const crosspad::RecStatus rs = st->recStatus();
    if (rs.recording) {
        char buf[16];
        auto* se = songs();
        const uint8_t count = rs.withSong && rs.waiting && se ? se->countInBeatsLeft() : 0;
        if (count) {
            std::snprintf(buf, sizeof(buf), "count %u", (unsigned)count);
        } else if (rs.withSong && rs.waiting) {
            std::snprintf(buf, sizeof(buf), "wait ...");
        } else if (rs.withSong && se) {
            /* Where the song is, as bar.beat: what a verse is counted in. */
            const double pos = se->positionBars();
            const uint32_t bar = (uint32_t)pos;
            const uint32_t beat = (uint32_t)((pos - bar) * song_view().beatsPerBar);
            std::snprintf(buf, sizeof(buf), "bar %u.%u", (unsigned)(bar + 1), (unsigned)(beat + 1));
        } else {
            const uint32_t t10 = rs.sampleRate ? (uint32_t)((uint64_t)rs.frames * 10 / rs.sampleRate) : 0;
            std::snprintf(buf, sizeof(buf), "%02u:%02u.%u", (unsigned)(t10 / 600), (unsigned)(t10 / 10 % 60),
                          (unsigned)(t10 % 10));
        }
        set_text(s_timeLabel, buf);
    }
    if (s_wasRecording && !rs.recording) {
        if (rs.error.empty() && rs.frames) {
            s_rate = rs.sampleRate;
            s_takeWithSong = rs.withSong;
            s_takeFrom = rs.fromBar;
            s_takeOrigin = 0;
            s_block = false;
            load_file(rs.file);
        } else if (rs.error.empty()) {
            /* Stopped without a fault and without a frame: the input gave
             * nothing, which "failed" with no reason never said. */
            set_text(s_info, info::kNothingCameIn);
        } else {
            say_reason(info::kTakeFailed, rs.error);
        }
    }
    if (s_wasRecording != rs.recording) show_transport();
    s_wasRecording = rs.recording;

    /* File jobs. */
    const crosspad::ToolJob job = st->job();
    if (job != crosspad::ToolJob::Busy) {
        if (s_ovPending) {
            s_ovPending = false;
            std::string note;                  // said over show_info()'s line
            if (job == crosspad::ToolJob::Ready) {
                crosspad::WaveOverview ov = st->overview();
                if (ov.file == s_file) {
                    s_ov = std::move(ov);
                    s_frames = s_ov.frames;
                    if (s_ov.sampleRate) s_rate = s_ov.sampleRate;
                    if (s_loading) {
                        s_start = 0;
                        s_end = s_frames;
                        s_loading = false;
                        if (s_block) {
                            /* An Arrange block: on the part of the file it plays. */
                            s_start = std::min(s_blockA, s_frames);
                            s_end = s_blockB ? std::min(s_blockB, s_frames) : s_frames;
                            if (s_end <= s_start) { s_start = 0; s_end = s_frames; }
                        /* The ends first, so a take with nothing to find keeps
                         * them even if the envelope is unreadable. */
                        } else if (auto_trim_on() && apply_auto_trim()) {
                            set_text(s_info, info::kAutoTrim);
                        }
                        show_marker_labels();
                    }
                }
            } else if (s_loading || !s_frames) {
                /* The take itself is unreadable (24-bit, float, not a WAV):
                 * the line keeps saying why instead of "reading ..." for ever. */
                s_loading = false;
                s_loadError = st->jobResult();
                if (s_loadError.empty()) s_loadError = "cannot read " + base_of(s_file);
            } else {
                note = st->jobResult();        // a zoom or redraw: the take stays
            }
            show_info();
            if (!note.empty()) set_text(s_info, note.c_str());
            if (s_wave) lv_obj_invalidate(s_wave);
        } else if (s_savePending) {
            s_savePending = false;
            if (job == crosspad::ToolJob::Ready) {
                say_named(info::kSavedLoop, base_of(st->jobResult()));
            } else {
                say_reason(info::kNotSaved, base_of(st->jobResult()));
            }
        } else if (s_normPending) {
            s_normPending = false;
            const std::string result = st->jobResult();
            char buf[96];
            if (job != crosspad::ToolJob::Ready) {
                std::snprintf(buf, sizeof(buf), "%s%s", info::kNotNormalized, result.c_str());
            } else if (result == s_file) {
                /* Within 0.1 dB of the peak already: nothing was written. */
                std::snprintf(buf, sizeof(buf), "%s", info::kAlreadyLoud);
            } else {
                /* The copy in the take's place, the markers kept: it is the
                 * same length, and a picture of it shows the new level. */
                s_file = result;
                s_ov = crosspad::WaveOverview{};
                request_view(0, 0);
                if (s_wave) lv_obj_invalidate(s_wave);
                if (s_block && block_takes_file(result)) {
                    std::snprintf(buf, sizeof(buf), info::kNormTrack, (unsigned)(s_blockTrack + 1));
                } else {
                    std::snprintf(buf, sizeof(buf), "%s", info::kNormFile);
                }
            }
            say_named(buf, base_of(result));
        } else if (s_fxPending) {
            s_fxPending = false;
            fx_done(job == crosspad::ToolJob::Ready, st->jobResult());
        } else if (s_viewWanted) {
            request_view(s_wantA, s_wantB);
        }
    } else if (s_normPending) {
        char buf[40];
        std::snprintf(buf, sizeof(buf), info::kNormalizingPct, (unsigned)st->jobProgress());
        set_text(s_info, buf);
    } else if (s_fxPending) {
        char buf[40];
        std::snprintf(buf, sizeof(buf), info::kApplyingFxPct, (unsigned)st->jobProgress());
        set_text(s_info, buf);
    }
    show_progress(st);

    /* A loop on its way into the song. */
    if (s_importPending) {
        auto* se = songs();
        const crosspad::SongOpState es = se ? se->editState() : crosspad::SongOpState::Failed;
        char buf[112];
        if (es == crosspad::SongOpState::Busy) {
            std::snprintf(buf, sizeof(buf), info::kIntoSongPct, (unsigned)se->editProgress());
        } else {
            s_importPending = false;
            if (es == crosspad::SongOpState::Ready) {
                std::snprintf(buf, sizeof(buf), info::kOnTrack, (unsigned)(s_arrTrack + 1),
                              (unsigned)(s_arrBar + 1));
                /* Arrange sent us here to fill a track and the take is on it:
                 * the loop closes where it started, and nothing is being
                 * filled any more. */
                crosspad::ArrangeFocus& f = crosspad::arrangeFocus();
                if (f.held() && !f.seq) {
                    f.clear();
                    crosspad_gui::mode_overlay_open_app("Arrange");
                    return;
                }
            } else {
                std::snprintf(buf, sizeof(buf), "%s", info::kNotInSong);
            }
            show_song();
        }
        set_text(s_info, buf);
    }
    /* The song opens after the screen, and can change under it. */
    static uint8_t songTicks = 0;
    if (++songTicks >= 20) { songTicks = 0; show_song(); show_transport(); }

    /* A moved marker restarts the loop once it has stopped moving. */
    if (s_reloop && lv_tick_elaps(s_movedAt) >= kReloopMs) {
        s_reloop = false;
        if (s_looping) st->preview(s_file, s_start, s_end, true);
    }
    if (s_looping && !st->previewing()) { s_looping = false; show_transport(); }
    move_head();
}

// ── building ───────────────────────────────────────────────────────────────

void style_button(lv_obj_t* b, int32_t w, int32_t h)
{
    lv_obj_set_size(b, CP_S(w), CP_S(h));
    lv_obj_set_style_pad_all(b, 0, 0);
    lv_obj_set_style_radius(b, CP_S(6), 0);
    lv_obj_set_style_shadow_width(b, 0, 0);
    lv_obj_set_style_bg_color(b, kPanel, 0);
    lv_obj_set_style_bg_color(b, kAccent, LV_STATE_EDITED);
    /* On the button, not the label: only the button is ever EDITED, and the
     * label takes the colour from it -- dark on the accent while turned. */
    lv_obj_set_style_text_color(b, kText, 0);
    lv_obj_set_style_text_color(b, kInk, LV_STATE_EDITED);
    focus_frame(b);
}

lv_obj_t* add_label(lv_obj_t* b, const char* text)
{
    lv_obj_t* l = lv_label_create(b);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_10, 0);
    lv_label_set_text(l, text);
    lv_obj_center(l);
    return l;
}

lv_obj_t* make_button(lv_obj_t* parent, int32_t w, const char* text, lv_event_cb_t cb, void* ud = nullptr)
{
    lv_obj_t* b = lv_button_create(parent);
    style_button(b, w, 22);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, ud);
    add_label(b, text);
    if (s_encGroup) lv_group_add_obj(s_encGroup, b);
    return b;
}

lv_obj_t* make_marker(lv_obj_t* parent, const char* text, bool isStart)
{
    lv_obj_t* b = lv_CreateEditableButton(parent);
    /* 46, not 56: a marker never shows more than "START", and the eight pixels
     * each of them gives up are what PLAY sits in. */
    style_button(b, 46, 22);
    void* ud = isStart ? (void*)1 : nullptr;
    lv_obj_add_event_cb(b, marker_cb, LV_EVENT_KEY, ud);
    /* Its own FINE and FAST: never sped up on top of them. */
    lv_obj_add_flag(b, crosspad_gui::kOwnEncoderSteps);
    lv_obj_add_event_cb(b, marker_cb, LV_EVENT_CLICKED, ud);
    lv_obj_add_event_cb(b, marker_cb, LV_EVENT_FOCUSED, ud);
    add_label(b, text);
    if (s_encGroup) lv_group_add_obj(s_encGroup, b);
    return b;
}

lv_obj_t* make_row(lv_obj_t* parent, int32_t h)
{
    lv_obj_t* r = lv_obj_create(parent);
    lv_obj_remove_style_all(r);
    lv_obj_set_size(r, LV_PCT(100), CP_S(h));
    lv_obj_set_flex_flow(r, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(r, CP_S(3), 0);
    lv_obj_remove_flag(r, LV_OBJ_FLAG_SCROLLABLE);
    return r;
}

lv_obj_t* make_meter(lv_obj_t* parent)
{
    lv_obj_t* m = lv_bar_create(parent);
    lv_obj_set_size(m, LV_PCT(100), CP_S(4));
    lv_bar_set_range(m, 0, 100);
    lv_obj_set_style_radius(m, CP_S(2), 0);
    lv_obj_set_style_radius(m, CP_S(2), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(m, kPanel, 0);
    lv_obj_set_style_bg_opa(m, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(m, kAccent, LV_PART_INDICATOR);
    lv_obj_set_style_anim_duration(m, 0, 0);
    return m;
}

/// A number the encoder turns (see number_step), in @p g.
lv_obj_t* make_number(lv_obj_t* parent, int32_t w, int32_t h, lv_event_cb_t cb, lv_group_t* g)
{
    lv_obj_t* b = lv_CreateEditableButton(parent);
    style_button(b, w, h);
    lv_obj_add_event_cb(b, cb, LV_EVENT_KEY, nullptr);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, nullptr);
    lv_obj_t* l = add_label(b, "");
    lv_obj_add_flag(l, LV_OBJ_FLAG_EVENT_BUBBLE);
    if (g) lv_group_add_obj(g, b);
    return b;
}

// ── to Arrange ─────────────────────────────────────────────────────────────

/// Bars the loop takes on the song's grid, its lead included.
uint32_t arr_bars(const SongView& v)
{
    const uint32_t len = s_arrLead + (s_end > s_start ? s_end - s_start : 0);
    return v.spBar ? std::max<uint32_t>(1, (len + v.spBar - 1) / v.spBar) : 1;
}

/// What the loop would do to the blocks on its track: nothing, or which go.
void show_arr()
{
    auto* se = songs();
    if (!se || !s_arrInfo) return;
    const SongView v = song_view();
    const uint32_t bars = arr_bars(v), to = s_arrBar + bars;
    int replaced = 0;
    bool cuts = false;
    {
        std::lock_guard<std::recursive_mutex> l(se->songMutex());
        for (const auto& c : se->song().tracks[s_arrTrack].clips) {
            if (c.bar >= s_arrBar && c.bar < to) ++replaced;
            else if (c.bar < s_arrBar && c.bar + c.bars > s_arrBar) cuts = true;
        }
    }
    char buf[128];
    int n = std::snprintf(buf, sizeof(buf), "Bars %u-%u on track %u", (unsigned)(s_arrBar + 1), (unsigned)to,
                          (unsigned)(s_arrTrack + 1));
    if (!replaced && !cuts) std::snprintf(buf + n, sizeof(buf) - n, ": free.");
    else std::snprintf(buf + n, sizeof(buf) - n, ": %d block%s there go%s.", replaced, replaced == 1 ? "" : "s",
                       cuts ? ", the one before is cut" : "");
    set_text(s_arrInfo, buf);
    char t[16];
    std::snprintf(t, sizeof(t), "TRACK %u", (unsigned)(s_arrTrack + 1));
    set_text(lv_obj_get_child(s_trackBtn, 0), t);
    std::snprintf(t, sizeof(t), "BAR %u", (unsigned)(s_arrBar + 1));
    set_text(lv_obj_get_child(s_barBtn, 0), t);
}

void track_cb(lv_event_t* e)
{
    const int step = number_step(e);
    if (!step) return;
    s_arrTrack = (uint8_t)std::max(0, std::min(crosspad::AudioSong::kTracks - 1, (int)s_arrTrack + step));
    show_arr();
}

void bar_cb(lv_event_t* e)
{
    const int step = number_step(e);
    if (!step) return;
    s_arrBar = (uint32_t)std::max<int64_t>(0, std::min<int64_t>(998, (int64_t)s_arrBar + step));
    show_arr();
}

void put_cb(lv_event_t*)
{
    auto* se = songs();
    if (!se) return;
    close_overlay();
    /* An Arrange block put back on its track takes its own place: the old one
     * goes first, or a START moved later would leave its head playing in
     * front of the trimmed copy. Undo brings it back. */
    if (s_block && s_arrTrack == s_blockTrack) {
        {
            std::lock_guard<std::recursive_mutex> l(se->songMutex());
            auto& cs = se->song().tracks[s_blockTrack].clips;
            for (size_t i = 0; i < cs.size(); ++i) {
                const auto& c = cs[i];
                if (c.bar == s_blockClip.bar && c.file == s_blockClip.file && c.offset == s_blockClip.offset) {
                    cs.erase(cs.begin() + (long)i);
                    break;
                }
            }
        }
        se->commit();
    }
    if (se->requestImport(s_file, s_start, s_end, s_arrTrack, s_arrBar, s_arrLead)) {
        s_importPending = true;
        set_text(s_info, info::kIntoSong);
    } else {
        set_text(s_info, info::kSongBusy);
    }
}

lv_obj_t* overlay_row()
{
    lv_obj_t* r = lv_obj_create(s_overlay);
    lv_obj_remove_style_all(r);
    lv_obj_set_size(r, LV_PCT(100), CP_S(30));
    lv_obj_set_flex_flow(r, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(r, CP_S(6), 0);
    lv_obj_remove_flag(r, LV_OBJ_FLAG_SCROLLABLE);
    return r;
}

// ── settings ───────────────────────────────────────────────────────────────

/// Ticking it is a request to see it: the take already on screen is trimmed
/// now rather than at the next one. Unticking leaves the markers where they
/// are -- they may have been turned by hand since -- and only stops the next
/// take being trimmed.
void autotrim_cb(lv_event_t* e)
{
    const bool on = lv_obj_has_state((lv_obj_t*)lv_event_get_target(e), LV_STATE_CHECKED);
    auto_trim_set(on);
    if (on && s_frames) {
        if (auto* st = tools()) st->stopPreview();
        s_looping = false;
        if (apply_auto_trim()) set_text(s_setInfo, "The markers are on the take.");
        else                   set_text(s_setInfo, "Nothing to cut off this take.");
        show_marker_labels();
        show_transport();
        if (s_wave) lv_obj_invalidate(s_wave);
    }
}

/// Hear it as a pad will: once, from START, rather than round and round like
/// LOOP beside it. A one-shot is how this trim is judged -- whether the hit
/// lands the instant it is struck -- and a loop hides exactly that, since the
/// second time round there is a tail sitting in front of the attack.
///
/// @p reportTo is where it answers: the line on the screen, or the Settings
/// window's own when that is covering it.
void play_once(lv_obj_t* reportTo)
{
    auto* st = tools();
    if (!st) return;
    if (!s_frames || s_end <= s_start) {
        set_text(reportTo, "Record a take, or pick one with FILES, first.");
        return;
    }
    st->stopPreview();
    s_looping = false;                 // the loop and the one-shot are not both on
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.2f s from START", (double)(s_end - s_start) / s_rate);
    set_text(reportTo, st->preview(s_file, s_start, s_end, false) ? buf : "Cannot play now.");
    show_transport();
}

void play_cb(lv_event_t*)          { play_once(s_info); }
void settings_play_cb(lv_event_t*) { play_once(s_setInfo); }

/// What the screen does by itself, as against what a button does. One
/// setting so far; the window is a list so the next one is a row, not a
/// redesign.
void show_settings()
{
    s_overlay = lv_obj_create(s_root);
    lv_obj_remove_style_all(s_overlay);
    lv_obj_set_size(s_overlay, LV_PCT(100), LV_PCT(100));
    lv_obj_add_flag(s_overlay, LV_OBJ_FLAG_FLOATING);
    lv_obj_set_style_bg_color(s_overlay, kBg, 0);
    lv_obj_set_style_bg_opa(s_overlay, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(s_overlay, CP_S(6), 0);
    lv_obj_set_style_pad_row(s_overlay, CP_S(5), 0);
    lv_obj_set_flex_flow(s_overlay, LV_FLEX_FLOW_COLUMN);
    s_overlayGroup = crosspad_gui::nav_group_open();
    lv_obj_t* t = lv_label_create(s_overlay);
    lv_obj_set_style_text_color(t, kText, 0);
    lv_label_set_text(t, LV_SYMBOL_SETTINGS " Settings");

    lv_obj_t* cb = lv_checkbox_create(s_overlay);
    lv_checkbox_set_text(cb, "Auto trim");
    lv_obj_set_width(cb, LV_PCT(100));
    lv_obj_set_style_text_color(cb, kText, 0);
    lv_obj_set_style_bg_color(cb, kPanel, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(cb, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_border_color(cb, kDim, LV_PART_INDICATOR);
    lv_obj_set_style_border_width(cb, CP_S(1), LV_PART_INDICATOR);
    lv_obj_set_style_radius(cb, CP_S(4), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(cb, kAccent, (lv_style_selector_t)LV_PART_INDICATOR | LV_STATE_CHECKED);
    lv_obj_set_style_text_color(cb, kInk, (lv_style_selector_t)LV_PART_INDICATOR | LV_STATE_CHECKED);
    /* The focus ring goes on the box, where the eye is; the theme's outline
     * round the whole row reads as the label being selected. */
    lv_obj_set_style_outline_width(cb, 0, LV_STATE_FOCUS_KEY);
    lv_obj_set_style_border_color(cb, kHead, (lv_style_selector_t)LV_PART_INDICATOR | LV_STATE_FOCUS_KEY);
    lv_obj_set_style_border_width(cb, CP_S(2), (lv_style_selector_t)LV_PART_INDICATOR | LV_STATE_FOCUS_KEY);
    if (auto_trim_on()) lv_obj_add_state(cb, LV_STATE_CHECKED);
    lv_obj_add_event_cb(cb, autotrim_cb, LV_EVENT_VALUE_CHANGED, nullptr);
    if (s_overlayGroup) lv_group_add_obj(s_overlayGroup, cb);

    overlay_note("START goes to the take's attack, END to where the sound "
                 "stops -- the room before and after is left out of the loop. "
                 "A take with no silence to cut keeps its ends.",
                 &lv_font_montserrat_10);

    overlay_item(LV_SYMBOL_PLAY " Play it once, as a pad would", settings_play_cb, nullptr);

    s_setInfo = lv_label_create(s_overlay);
    lv_obj_set_style_text_font(s_setInfo, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(s_setInfo, kDim, 0);
    lv_obj_set_width(s_setInfo, LV_PCT(100));
    lv_label_set_long_mode(s_setInfo, LV_LABEL_LONG_DOT);
    lv_label_set_text(s_setInfo, "");

    overlay_item(LV_SYMBOL_CLOSE " Close", [](lv_event_t*) { close_overlay(); }, nullptr);
    if (s_overlayGroup) lv_group_focus_obj(cb);
}

void settings_cb(lv_event_t*)
{
    if (s_overlay) return;
    show_settings();
}

// ── FX ─────────────────────────────────────────────────────────────────────

/// Neutral, the length kept: a clip on a song's bars is what FX is for.
void fx_reset()
{
    s_fx = crosspad::SampleFx{};
    s_fx.keepLength = true;
    s_lpStep = crosspad::kFxCutoffCount;
    s_hpStep = -1;
}

/// Where APPLY writes @p path's copy: beside it, what was set in its name --
/// "<name>_p+3k_h125_l8000.wav", "k" for the length kept.
std::string fx_path(const std::string& path, const crosspad::SampleFx& fx)
{
    const size_t dot = path.rfind('.');
    const size_t slash = path.rfind('/');
    std::string out = dot != std::string::npos && (slash == std::string::npos || dot > slash) ? path.substr(0, dot) : path;
    char buf[16];
    if (fx.semitones) {
        std::snprintf(buf, sizeof(buf), "_p%+d%s", fx.semitones, fx.keepLength ? "k" : "");
        out += buf;
    }
    if (fx.hpHz) { std::snprintf(buf, sizeof(buf), "_h%u", (unsigned)fx.hpHz); out += buf; }
    if (fx.lpHz) { std::snprintf(buf, sizeof(buf), "_l%u", (unsigned)fx.lpHz); out += buf; }
    return out + ".wav";
}

void cutoff_text(char* buf, size_t n, const char* name, uint16_t hz)
{
    if (!hz)            std::snprintf(buf, n, "%s off", name);
    else if (hz < 1000) std::snprintf(buf, n, "%s %u Hz", name, (unsigned)hz);
    else                std::snprintf(buf, n, "%s %.1f kHz", name, (double)hz / 1000.0);
}

void show_fx()
{
    if (!s_fxPitchBtn) return;
    char buf[32];
    if (s_fx.semitones) std::snprintf(buf, sizeof(buf), "PITCH %+d st", s_fx.semitones);
    else                std::snprintf(buf, sizeof(buf), "PITCH 0");
    set_text(lv_obj_get_child(s_fxPitchBtn, 0), buf);
    set_text(lv_obj_get_child(s_fxModeBtn, 0), s_fx.keepLength ? "KEEP LENGTH" : "TAPE");
    cutoff_text(buf, sizeof(buf), "LOW PASS", s_fx.lpHz);
    set_text(lv_obj_get_child(s_fxLpBtn, 0), buf);
    cutoff_text(buf, sizeof(buf), "HIGH PASS", s_fx.hpHz);
    set_text(lv_obj_get_child(s_fxHpBtn, 0), buf);
    set_text(s_fxNote, s_fx.keepLength
                           ? "KEEP: the pitch moves, the length and the bars stay."
                           : "TAPE: higher is shorter, lower is longer, as a turntable.");
}

void fx_pitch_cb(lv_event_t* e)
{
    const int step = number_step(e);
    if (!step) return;
    s_fx.semitones = std::max(-crosspad::SliceMath::kMaxSemitones,
                              std::min(crosspad::SliceMath::kMaxSemitones, s_fx.semitones + step));
    show_fx();
}

void fx_mode_cb(lv_event_t*)
{
    s_fx.keepLength = !s_fx.keepLength;
    show_fx();
}

void fx_lp_cb(lv_event_t* e)
{
    const int step = number_step(e);
    if (!step) return;
    s_lpStep = std::max(0, std::min(crosspad::kFxCutoffCount, s_lpStep + step));
    s_fx.lpHz = s_lpStep < crosspad::kFxCutoffCount ? crosspad::kFxCutoffs[s_lpStep] : 0;
    show_fx();
}

void fx_hp_cb(lv_event_t* e)
{
    const int step = number_step(e);
    if (!step) return;
    s_hpStep = std::max(-1, std::min(crosspad::kFxCutoffCount - 1, s_hpStep + step));
    s_fx.hpHz = s_hpStep >= 0 ? crosspad::kFxCutoffs[s_hpStep] : 0;
    show_fx();
}

/// The marked loop once, through the filters and the pitch as they are set.
/// The audition can only play a pitch as TAPE does; KEEP is heard right after
/// APPLY.
void fx_listen_cb(lv_event_t*)
{
    auto* st = tools();
    if (!st || s_end <= s_start) return;
    st->stopPreview();
    s_looping = false;
    crosspad::PreviewSound snd;
    snd.semitones = (int8_t)s_fx.semitones;
    snd.hpHz = s_fx.hpHz;
    snd.lpHz = s_fx.lpHz;
    const bool ok = st->previewAs(s_file, s_start, s_end, false, snd);
    set_text(s_fxInfo, !ok ? "Cannot play now."
                           : (s_fx.semitones && s_fx.keepLength ? "Playing -- the pitch as TAPE; APPLY keeps the length."
                                                                : "Playing the marked loop."));
    show_transport();
}

/// A copy of the whole take rendered with the FX, beside it -- the take is
/// never written over -- then on screen in its place, and on its track for a
/// block Arrange opened here.
void fx_apply_cb(lv_event_t*)
{
    auto* st = tools();
    if (!st || !s_frames || s_fxPending) return;
    if (!s_fx.any()) { set_text(s_fxInfo, "Nothing set -- turn PITCH or a filter first."); return; }
    st->stopPreview();
    s_looping = false;
    crosspad::SampleFx fx = s_fx;
    if (!fx.semitones) fx.keepLength = false;      // the file's name and the render agree on what was done
    if (!st->requestRendered(s_file, copy_path(fx_path(s_file, fx)), fx)) {
        set_text(s_fxInfo, "The card is busy -- press APPLY again.");
        return;
    }
    s_fxApplied = fx;
    s_fxPending = true;
    close_overlay();
    set_text(s_info, info::kApplyingFx);
    show_transport();
}

/// What APPLY came to, from the tick: the copy on screen, the markers on the
/// same sound -- moved by TAPE's ratio, as the copy is -- and the FX back to
/// neutral.
void fx_done(bool ok, const std::string& result)
{
    char buf[112];
    if (!ok) {
        say_reason(info::kFxNotApplied, result);
        return;
    }
    const double ratio = s_fxApplied.semitones && !s_fxApplied.keepLength
                             ? crosspad::SliceMath::pitchRatio(s_fxApplied.semitones) : 1.0;
    if (ratio != 1.0) {
        s_start = (uint32_t)((double)s_start / ratio);
        s_end = (uint32_t)((double)s_end / ratio);
        s_takeOrigin = (uint32_t)((double)s_takeOrigin / ratio);
        s_frames = crosspad::SliceMath::pitchedFrames(s_frames, ratio);
    }
    s_file = result;
    s_ov = crosspad::WaveOverview{};
    request_view(0, 0);
    if (s_wave) lv_obj_invalidate(s_wave);
    if (s_block && block_takes_file(result, ratio)) {
        std::snprintf(buf, sizeof(buf), info::kFxTrack, (unsigned)(s_blockTrack + 1));
    } else {
        std::snprintf(buf, sizeof(buf), "%s", info::kFxFile);
    }
    say_named(buf, base_of(result));
    fx_reset();
}

/// A button for the FX window: in its group, not the screen's.
lv_obj_t* fx_button(lv_obj_t* row, int32_t w, const char* text, lv_event_cb_t cb, lv_group_t* g)
{
    lv_obj_t* b = make_button(row, w, text, cb, nullptr);
    lv_obj_set_height(b, CP_S(30));
    lv_group_remove_obj(b);
    if (g) lv_group_add_obj(g, b);
    return b;
}

/// The effects, a window over the take: the first two, pitch and the
/// filters, and a row each for the ones to come.
void fx_cb(lv_event_t*)
{
    auto* st = tools();
    if (!st || s_overlay || st->recStatus().recording) return;
    if (!s_frames || s_end <= s_start) { set_text(s_info, info::kNeedsTake); return; }
    if (s_fxPending) return;

    s_overlay = lv_obj_create(s_root);
    lv_obj_remove_style_all(s_overlay);
    lv_obj_set_size(s_overlay, LV_PCT(100), LV_PCT(100));
    lv_obj_add_flag(s_overlay, LV_OBJ_FLAG_FLOATING);
    lv_obj_set_style_bg_color(s_overlay, kBg, 0);
    lv_obj_set_style_bg_opa(s_overlay, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(s_overlay, CP_S(6), 0);
    lv_obj_set_style_pad_row(s_overlay, CP_S(5), 0);
    lv_obj_set_flex_flow(s_overlay, LV_FLEX_FLOW_COLUMN);
    lv_obj_remove_flag(s_overlay, LV_OBJ_FLAG_SCROLLABLE);
    lv_group_t* g = nullptr;
    s_overlayGroup = crosspad_gui::nav_group_open();
    g = s_overlayGroup;
    lv_obj_t* t = lv_label_create(s_overlay);
    lv_obj_set_style_text_color(t, kText, 0);
    lv_obj_set_size(t, LV_PCT(100), CP_S(16));
    lv_label_set_long_mode(t, LV_LABEL_LONG_DOT);
    const std::string title = "FX  " + base_of(s_file);
    lv_label_set_text(t, title.c_str());

    lv_obj_t* r1 = overlay_row();
    s_fxPitchBtn = make_number(r1, 148, 30, fx_pitch_cb, g);
    s_fxModeBtn = fx_button(r1, 148, "", fx_mode_cb, g);
    lv_obj_t* r2 = overlay_row();
    s_fxLpBtn = make_number(r2, 148, 30, fx_lp_cb, g);
    s_fxHpBtn = make_number(r2, 148, 30, fx_hp_cb, g);

    s_fxNote = lv_label_create(s_overlay);
    lv_obj_set_style_text_font(s_fxNote, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(s_fxNote, kDim, 0);
    lv_obj_set_width(s_fxNote, LV_PCT(100));
    lv_label_set_long_mode(s_fxNote, LV_LABEL_LONG_WRAP);
    lv_label_set_text(s_fxNote, "");

    s_fxInfo = lv_label_create(s_overlay);
    lv_obj_set_style_text_font(s_fxInfo, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(s_fxInfo, kText, 0);
    lv_obj_set_size(s_fxInfo, LV_PCT(100), CP_S(12));
    lv_label_set_long_mode(s_fxInfo, LV_LABEL_LONG_DOT);
    lv_label_set_text(s_fxInfo, s_block ? "APPLY: a copy, and the block plays it." : "APPLY: a copy beside the take.");

    lv_obj_t* act = overlay_row();
    fx_button(act, 96, LV_SYMBOL_PLAY " LISTEN", fx_listen_cb, g);
    lv_obj_t* apply = fx_button(act, 96, LV_SYMBOL_OK " APPLY", fx_apply_cb, g);
    lv_obj_set_style_bg_color(apply, kAccent, 0);
    lv_obj_set_style_text_color(apply, kInk, 0);
    fx_button(act, 96, LV_SYMBOL_CLOSE " CLOSE", [](lv_event_t*) { close_overlay(); }, g);
    if (g) lv_group_focus_obj(s_fxPitchBtn);
    show_fx();
}

/// The marked loop into the song: a synced take goes where it was sung --
/// the bar under START, the rest of that bar before START kept as silence
/// -- on the first track with room there; any other take after the last
/// block of the first empty track. Both can be turned before PUT.
void arr_cb(lv_event_t*)
{
    auto* st = tools();
    auto* se = songs();
    if (!st || s_overlay || st->recStatus().recording) return;
    if (!se) { set_text(s_info, info::kNoSongs); return; }
    if (!s_frames || s_end <= s_start) { set_text(s_info, info::kNeedsTake); return; }
    const SongView v = song_view();
    if (!v.open) { set_text(s_info, info::kSongNotOpen); return; }
    /* Frame s_takeOrigin of the file sounds on bar s_takeFrom: START lands as
     * many bars and frames from there -- before it, too, for a block whose
     * START was moved earlier than the part it played. */
    const int64_t spb = v.spBar ? (int64_t)v.spBar : 1;
    const int64_t rel = (int64_t)s_start - (int64_t)s_takeOrigin;
    const int64_t shift = rel >= 0 ? rel / spb : -((-rel + spb - 1) / spb);
    s_arrLead = s_takeWithSong && v.spBar ? (uint32_t)(rel - shift * spb) : 0;
    {
        std::lock_guard<std::recursive_mutex> l(se->songMutex());
        const crosspad::AudioSong& song = se->song();
        const int last = crosspad::AudioSong::kTracks - 1;
        if (s_takeWithSong) {
            const int64_t bar = (int64_t)s_takeFrom + shift;
            s_arrBar = bar > 0 ? (uint32_t)bar : 0;
            if (bar < 0) s_arrLead = 0;   // the song has nothing before its bar one
            const uint32_t to = s_arrBar + arr_bars(v);
            s_arrTrack = (uint8_t)last;
            for (int t = 0; t <= last; ++t) {
                bool free = true;
                for (const auto& c : song.tracks[t].clips) free = free && (c.bar + c.bars <= s_arrBar || c.bar >= to);
                if (free) { s_arrTrack = (uint8_t)t; break; }
            }
        } else {
            s_arrTrack = (uint8_t)last;
            for (int t = 0; t <= last; ++t) {
                if (song.tracks[t].clips.empty()) { s_arrTrack = (uint8_t)t; break; }
            }
            s_arrBar = song.trackEnd(s_arrTrack);
        }
        /* Arrange sent us to fill one particular track: that one, whatever
         * the guess above picked. The player chose AUDIO on "New track" and
         * this take is what goes on it -- putting it anywhere else would
         * leave the track they just made empty. Still turnable before PUT. */
        const crosspad::ArrangeFocus& f = crosspad::arrangeFocus();
        if (f.held() && !f.seq && song.tracks[f.track].kind != crosspad::TrackKind::Seq) {
            s_arrTrack = (uint8_t)f.track;
            if (!s_takeWithSong) s_arrBar = song.trackEnd(s_arrTrack);
        }
    }

    s_overlay = lv_obj_create(s_root);
    lv_obj_remove_style_all(s_overlay);
    lv_obj_set_size(s_overlay, LV_PCT(100), LV_PCT(100));
    lv_obj_add_flag(s_overlay, LV_OBJ_FLAG_FLOATING);
    lv_obj_set_style_bg_color(s_overlay, kBg, 0);
    lv_obj_set_style_bg_opa(s_overlay, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(s_overlay, CP_S(8), 0);
    lv_obj_set_style_pad_row(s_overlay, CP_S(8), 0);
    lv_obj_set_flex_flow(s_overlay, LV_FLEX_FLOW_COLUMN);
    lv_group_t* g = nullptr;
    s_overlayGroup = crosspad_gui::nav_group_open();
    g = s_overlayGroup;
    lv_obj_t* t = lv_label_create(s_overlay);
    lv_obj_set_style_text_color(t, kText, 0);
    lv_obj_set_width(t, LV_PCT(100));
    lv_label_set_long_mode(t, LV_LABEL_LONG_DOT);
    char buf[80];
    std::snprintf(buf, sizeof(buf), "To Arrange: %s, %d BPM", v.name.c_str(), v.bpm);
    lv_label_set_text(t, buf);

    lv_obj_t* src = lv_label_create(s_overlay);
    lv_obj_set_style_text_font(src, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(src, kDim, 0);
    std::snprintf(buf, sizeof(buf), "%s, %.2f s from the markers%s", base_of(s_file).c_str(),
                  (double)(s_end - s_start) / s_rate, s_takeWithSong ? ", where it was sung" : "");
    lv_label_set_text(src, buf);

    lv_obj_t* row = overlay_row();
    s_trackBtn = make_number(row, 96, 30, track_cb, g);
    s_barBtn = make_number(row, 96, 30, bar_cb, g);

    s_arrInfo = lv_label_create(s_overlay);
    lv_obj_set_style_text_font(s_arrInfo, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(s_arrInfo, kText, 0);
    lv_obj_set_width(s_arrInfo, LV_PCT(100));
    lv_label_set_long_mode(s_arrInfo, LV_LABEL_LONG_WRAP);
    lv_label_set_text(s_arrInfo, "");

    lv_obj_t* act = overlay_row();
    lv_obj_t* put = make_button(act, 96, LV_SYMBOL_OK " PUT", put_cb, nullptr);
    lv_obj_set_height(put, CP_S(30));
    lv_obj_set_style_bg_color(put, kAccent, 0);
    lv_obj_set_style_text_color(lv_obj_get_child(put, 0), kInk, 0);
    lv_obj_t* cancel = make_button(act, 96, LV_SYMBOL_CLOSE " CANCEL", [](lv_event_t*) { close_overlay(); }, nullptr);
    lv_obj_set_height(cancel, CP_S(30));
    /* make_button() put them in the screen's group; they belong to this one. */
    for (lv_obj_t* b : {put, cancel}) {
        lv_group_remove_obj(b);
        if (g) lv_group_add_obj(g, b);
    }
    if (g) lv_group_focus_obj(put);
    show_arr();
}

/// CLIP EDIT on an Arrange audio track: the block of it on @p f's bar -- the
/// one picked, or the one under the playhead -- here, its WAV with the
/// markers on the part it plays, lined up with the song where it sits. No
/// block there -- a new track, an empty bar -- and the screen is empty,
/// ready to record into the track: the last session's take stayed on it and
/// ARR offered that one for the new track.
void open_block(const crosspad::ArrangeFocus& f)
{
    auto* se = songs();
    if (!se) return;
    std::string path;
    {
        std::lock_guard<std::recursive_mutex> l(se->songMutex());
        const crosspad::AudioSong& song = se->song();
        const auto& cs = song.tracks[f.track].clips;
        for (size_t i = 0; i < cs.size() && path.empty(); ++i) {
            uint32_t end = cs[i].bar + cs[i].bars;
            if (i + 1 < cs.size()) end = std::min(end, cs[i + 1].bar);
            if (cs[i].file.empty() || f.bar < cs[i].bar || f.bar >= end) continue;
            s_blockClip = cs[i];
            path = song.clipPath(cs[i].file);
        }
    }
    if (path.empty()) {
        if (auto* st = tools()) st->stopPreview();
        s_file.clear();
        s_frames = 0;
        s_start = s_end = 0;
        s_ov = crosspad::WaveOverview{};
        s_loading = false;
        s_loadError.clear();
        s_takeWithSong = false;
        s_takeFrom = s_takeOrigin = 0;
        return;
    }
    s_block = true;
    s_blockTrack = (uint8_t)f.track;
    s_blockA = s_blockClip.offset;
    s_blockB = s_blockClip.frames ? s_blockClip.offset + s_blockClip.frames : 0;
    s_takeWithSong = true;
    s_takeFrom = s_blockClip.bar;
    s_takeOrigin = s_blockClip.offset;
    s_from = s_blockClip.bar;
    load_file(path);
}

// ── where it is, for a computer that shows it ──────────────────────────────

/// The take as the card names it: the view's card is elsewhere.
std::string card_path(const std::string& path)
{
    auto* st = tools();
    const std::string root = st ? st->cardRoot() : std::string();
    return !root.empty() && path.compare(0, root.size(), root) == 0 ? path.substr(root.size()) : path;
}

/// The sentences that stay until something else is said and that nothing on
/// this screen can be asked for again. 0 = the line says none of them.
const char* const kSaid[] = {
    "",
    info::kAutoTrim,       info::kPreNeedsSync,    info::kUsbNeedsAudio,  info::kPitchNeedsOne,
    info::kNoInstruments,  info::kEngineBusy,      info::kPadsPlayIt,     info::kInstrumentFail,
    info::kSongNotOpen,    info::kSongEmpty,       info::kCannotRecord,   info::kNothingCameIn,
    info::kNormBusy,       info::kNormalizing,     info::kSavingLoop,     info::kApplyingFx,
    info::kIntoSong,       info::kSongBusy,        info::kNeedsTake,      info::kNoSongs,
};
/* The Settings window's answers; the last one is made from the markers. */
const char* const kSetSaid[] = {
    "", "The markers are on the take.", "Nothing to cut off this take.",
    "Record a take, or pick one with FILES, first.", "Cannot play now.",
};
const char* const kFxSaid[] = {
    "", "Cannot play now.", "Playing -- the pitch as TAPE; APPLY keeps the length.", "Playing the marked loop.",
    "Nothing set -- turn PITCH or a filter first.", "The card is busy -- press APPLY again.",
};

template <size_t N>
int said_of(lv_obj_t* label, const char* const (&list)[N])
{
    if (!label) return 0;
    const char* text = lv_label_get_text(label);
    for (size_t i = 1; i < N; ++i)
        if (std::strcmp(text, list[i]) == 0) return (int)i;
    return 0;
}

/// A marker turned or not: the button the encoder holds, as marker_cb has it.
void set_marker_edit(Edit start, Edit end)
{
    if (start == s_editStart && end == s_editEnd) return;
    lv_obj_t* b = start != Edit::None ? s_startBtn : (end != Edit::None ? s_endBtn : nullptr);
    if (b && s_encGroup) {
        lv_group_focus_obj(b);
        lv_group_set_editing(s_encGroup, true);
    } else if (s_encGroup) {
        lv_group_set_editing(s_encGroup, false);
    }
    s_editStart = start;
    s_editEnd = end;
}

void place(crosspad_gui::Place& p)
{
    enum Window { None, Settings, Fx, ToArrange };
    auto* st = tools();
    if (!st) return;
    /* The files lie over everything: nothing under them is said, or the two
     * folders of the browser would leave no room for it. */
    bool browsing = s_explorer != nullptr;
    p.flag(browsing);
    const crosspad_gui::FileExplorerPlace files(p);
    const auto openFiles = [] { files_cb(nullptr); };
    if (browsing) {
        if (!p.arrived()) return;
        close_overlay();
        files.show(p, openFiles);
        return;
    }

    int window = !s_overlay ? None : s_setInfo ? Settings : s_fxPitchBtn ? Fx : s_trackBtn ? ToArrange : None;
    std::string file = card_path(s_file);
    int input = (int)st->input();
    bool sync = s_sync, touched = s_fromTouched, withSong = s_takeWithSong, block = s_block, looping = s_looping;
    int from = (int)s_from, pre = s_preBars, bars = s_bars, takeFrom = (int)s_takeFrom;
    int origin = (int)s_takeOrigin, track = s_blockTrack, blockBar = (int)s_blockClip.bar;
    int start = (int)s_start, end = (int)s_end, viewA = (int)s_viewA, viewB = (int)s_viewB;
    int editStart = (int)s_editStart, editEnd = (int)s_editEnd;
    /* The time stays on the screen after a take; while one runs it moves. */
    std::string time = st->recStatus().recording || !s_timeLabel ? "" : lv_label_get_text(s_timeLabel);
    int said = said_of(s_info, kSaid);
    bool drawn = !s_ov.lo.empty();
    /* "Saved the loop as ...": only its name differs from take to take. */
    const std::string line = s_info ? lv_label_get_text(s_info) : "";
    const std::string lead(info::kSavedLoop, std::strlen(info::kSavedLoop) - 2);
    std::string saved = window == None && line.compare(0, lead.size(), lead) == 0 ? line.substr(lead.size()) : "";
    p.num(window, None, ToArrange);
    p.path(file, 72);
    p.num(input, 0, 4);
    p.flag(sync);
    p.flag(touched);
    p.flag(withSong);
    p.flag(block);
    p.flag(looping);
    p.num(from, 0, INT32_MAX);
    p.num(pre, 0, 2);
    p.num(bars, 1, 8);
    p.num(takeFrom, 0, INT32_MAX);
    p.num(origin, 0, INT32_MAX);
    p.num(track, 0, crosspad::AudioSong::kTracks - 1);
    p.num(blockBar, 0, UINT16_MAX);
    p.num(start, 0, INT32_MAX);
    p.num(end, 0, INT32_MAX);
    p.num(viewA, 0, INT32_MAX);
    p.num(viewB, 0, INT32_MAX);
    p.num(editStart, 0, (int)Edit::Fine);
    p.num(editEnd, 0, (int)Edit::Fine);
    p.text(time, 12);
    p.num(said, 0, (int)(sizeof(kSaid) / sizeof(kSaid[0])) - 1);
    p.flag(drawn);
    if (window == None) p.text(saved, 24);

    bool trim = auto_trim_on();
    int setSaid = said_of(s_setInfo, kSetSaid);
    if (window == Settings && s_setInfo && !setSaid && *lv_label_get_text(s_setInfo))
        setSaid = (int)(sizeof(kSetSaid) / sizeof(kSetSaid[0]));
    int semis = s_fx.semitones, lp = s_lpStep, hp = s_hpStep, fxSaid = said_of(s_fxInfo, kFxSaid);
    bool keep = s_fx.keepLength;
    int arrTrack = s_arrTrack, arrBar = (int)s_arrBar, arrLead = (int)s_arrLead;
    if (window == Settings) {
        p.flag(trim);
        p.num(setSaid, 0, (int)(sizeof(kSetSaid) / sizeof(kSetSaid[0])));
    } else if (window == Fx) {
        p.num(semis, -crosspad::SliceMath::kMaxSemitones, crosspad::SliceMath::kMaxSemitones);
        p.flag(keep);
        p.num(lp, 0, crosspad::kFxCutoffCount);
        p.num(hp, -1, crosspad::kFxCutoffCount - 1);
        p.num(fxSaid, 0, (int)(sizeof(kFxSaid) / sizeof(kFxSaid[0])) - 1);
    } else if (window == ToArrange) {
        p.num(arrTrack, 0, crosspad::AudioSong::kTracks - 1);
        p.num(arrBar, 0, INT32_MAX);
        p.num(arrLead, 0, INT32_MAX);
    }
    if (!p.arrived()) return;

    files.show(p, openFiles);
    if (file != card_path(s_file)) {
        const std::string path = file.empty() ? file : crosspad_gui::getGuiPlatform().storagePath(file);
        if (!path.empty()) {
            std::FILE* f = std::fopen(path.c_str(), "rb");
            if (!f) return p.later();           // the take is still on its way here
            std::fclose(f);
        }
        close_overlay();                        // it was made for the other take
        load_file(path);
        s_loading = false;                      // the markers come with the place, not with the picture
    }
    if (input != (int)st->input()) select_input(input);
    s_sync = sync;
    s_fromTouched = touched;
    s_takeWithSong = withSong;
    s_block = block;
    s_looping = looping;
    s_from = (uint32_t)from;
    s_preBars = (uint8_t)pre;
    s_bars = (uint8_t)bars;
    s_takeFrom = (uint32_t)takeFrom;
    s_takeOrigin = (uint32_t)origin;
    s_blockTrack = (uint8_t)track;
    s_blockClip.bar = (uint16_t)blockBar;
    s_start = (uint32_t)start;
    s_end = (uint32_t)end;
    set_marker_edit((Edit)editStart, (Edit)editEnd);
    if ((uint32_t)viewA != s_viewA || (uint32_t)viewB != s_viewB) request_view((uint32_t)viewA, (uint32_t)viewB);
    show_song();
    show_transport();
    show_marker_labels();
    show_info();
    if (said) set_text(s_info, kSaid[said]);
    if (!saved.empty()) say_named(info::kSavedLoop, saved);
    /* A file made a moment ago may get here after the first try to draw it. */
    if (drawn && s_ov.lo.empty() && !s_file.empty()) {
        if (!s_ovPending && !s_viewWanted) {
            s_loadError.clear();
            request_view(s_viewA, s_viewB);
        }
        p.later();
    }
    if (!time.empty()) set_text(s_timeLabel, time.c_str());
    if (s_wave) lv_obj_invalidate(s_wave);

    const int open = !s_overlay ? None : s_setInfo ? Settings : s_fxPitchBtn ? Fx : s_trackBtn ? ToArrange : None;
    if (open != window) close_overlay();
    if (window == Settings) {
        auto* cfg = crosspad::CrosspadSettings::getInstance();
        if (cfg && cfg->recorderAutoTrim != trim) {
            cfg->recorderAutoTrim = trim;       // for the box only: a view saves nothing
            close_overlay();
        }
        if (!s_overlay) show_settings();
        if (setSaid < (int)(sizeof(kSetSaid) / sizeof(kSetSaid[0]))) {
            set_text(s_setInfo, kSetSaid[setSaid]);
        } else {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "%.2f s from START", (double)(s_end - s_start) / s_rate);
            set_text(s_setInfo, buf);
        }
    } else if (window != None) {
        if (!s_frames || s_end <= s_start) return p.later();       // the picture is still to come
        if (!s_overlay) {
            if (window == Fx) fx_cb(nullptr);
            else              arr_cb(nullptr);
        }
        if (!s_overlay) return p.later();
        if (window == Fx) {
            s_fx.semitones = semis;
            s_fx.keepLength = keep;
            s_lpStep = lp;
            s_hpStep = hp;
            s_fx.lpHz = lp < crosspad::kFxCutoffCount ? crosspad::kFxCutoffs[lp] : 0;
            s_fx.hpHz = hp >= 0 ? crosspad::kFxCutoffs[hp] : 0;
            show_fx();
            if (fxSaid) set_text(s_fxInfo, kFxSaid[fxSaid]);
        } else {
            s_arrTrack = (uint8_t)arrTrack;
            s_arrBar = (uint32_t)arrBar;
            s_arrLead = (uint32_t)arrLead;
            show_arr();
        }
    }
}

} // namespace

lv_obj_t* Recorder_create(lv_obj_t* parent, App* app)
{
    s_encGroup = crosspad_gui::nav_group_open();
    s_container = parent;
    if (!s_fx.any()) fx_reset();

    /* Sent by Arrange to fill an audio track: the take is for that song, from
     * where its playhead stood -- SYNC on, FROM there. */
    {
        const crosspad::ArrangeFocus& f = crosspad::arrangeFocus();
        s_block = false;               // the last visit's block is not this one's
        if (f.held() && !f.seq) {
            s_sync = true;
            s_from = f.bar;
            s_fromTouched = true;
            open_block(f);
        }
    }

    s_root = lv_obj_create(parent);
    lv_obj_set_size(s_root, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(s_root, kBg, 0);
    lv_obj_set_style_border_width(s_root, 0, 0);
    lv_obj_set_style_radius(s_root, 0, 0);
    lv_obj_set_style_pad_all(s_root, CP_S(5), 0);
    lv_obj_set_style_pad_row(s_root, CP_S(4), 0);
    lv_obj_set_flex_flow(s_root, LV_FLEX_FLOW_COLUMN);
    lv_obj_remove_flag(s_root, LV_OBJ_FLAG_SCROLLABLE);

    // -- input, take, time --
    lv_obj_t* top = make_row(s_root, 22);
    make_button(top, 30, LV_SYMBOL_LEFT, back_cb, app);
    s_inBtn = make_button(top, 48, "MIC", input_cb);
    s_recBtn = make_button(top, 64, "REC", rec_cb);
    s_timeLabel = lv_label_create(top);
    lv_obj_set_flex_grow(s_timeLabel, 1);
    lv_obj_set_style_text_color(s_timeLabel, kText, 0);
    lv_obj_set_style_text_align(s_timeLabel, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(s_timeLabel, "00:00.0");
    make_button(top, 50, LV_SYMBOL_DIRECTORY " FILES", files_cb);
    make_button(top, 26, LV_SYMBOL_SETTINGS, settings_cb);

    // -- with the song --
    lv_obj_t* songRow = make_row(s_root, 22);
    s_syncBtn = make_button(songRow, 44, "SYNC", sync_cb);
    s_preBtn = make_button(songRow, 40, "PRE", pre_cb);
    lv_group_t* encGroup = nullptr;
    encGroup = s_encGroup;
    s_fromBtn = make_number(songRow, 54, 22, from_cb, encGroup);
    make_button(songRow, 30, "FX", fx_cb);
    s_songLabel = lv_label_create(songRow);
    lv_obj_set_flex_grow(s_songLabel, 1);
    lv_obj_set_style_text_font(s_songLabel, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(s_songLabel, kDim, 0);
    lv_label_set_long_mode(s_songLabel, LV_LABEL_LONG_DOT);
    lv_obj_set_height(s_songLabel, lv_font_get_line_height(&lv_font_montserrat_10));   // one line: DOT only
    lv_label_set_text(s_songLabel, "");
    make_button(songRow, 50, LV_SYMBOL_RIGHT " ARR", arr_cb);

    // -- meter --
    s_meter[0] = make_meter(s_root);
    s_meter[1] = make_meter(s_root);

    // -- the take --
    s_wave = lv_obj_create(s_root);
    lv_obj_remove_style_all(s_wave);
    lv_obj_set_width(s_wave, LV_PCT(100));
    lv_obj_set_flex_grow(s_wave, 1);
    lv_obj_set_style_bg_color(s_wave, kPanel, 0);
    lv_obj_set_style_bg_opa(s_wave, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_wave, CP_S(6), 0);
    lv_obj_set_style_pad_all(s_wave, CP_S(3), 0);
    lv_obj_remove_flag(s_wave, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(s_wave, wave_draw_cb, LV_EVENT_DRAW_MAIN_END, nullptr);

    s_progress = lv_obj_create(s_wave);
    lv_obj_remove_style_all(s_progress);
    lv_obj_set_size(s_progress, LV_PCT(70), LV_SIZE_CONTENT);
    lv_obj_center(s_progress);
    lv_obj_set_flex_flow(s_progress, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(s_progress, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(s_progress, CP_S(4), 0);
    lv_obj_remove_flag(s_progress, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(s_progress, LV_OBJ_FLAG_CLICKABLE);
    s_progressLabel = lv_label_create(s_progress);
    lv_obj_set_style_text_font(s_progressLabel, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(s_progressLabel, kText, 0);
    lv_label_set_text(s_progressLabel, "");
    s_progressBar = lv_bar_create(s_progress);
    lv_obj_set_size(s_progressBar, LV_PCT(100), CP_S(6));
    lv_bar_set_range(s_progressBar, 0, 100);
    lv_obj_set_style_radius(s_progressBar, CP_S(3), 0);
    lv_obj_set_style_radius(s_progressBar, CP_S(3), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s_progressBar, kBg, 0);
    lv_obj_set_style_bg_opa(s_progressBar, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(s_progressBar, kWave, LV_PART_INDICATOR);
    lv_obj_set_style_anim_duration(s_progressBar, 0, 0);
    lv_obj_add_flag(s_progress, LV_OBJ_FLAG_HIDDEN);

    s_info = lv_label_create(s_root);
    lv_obj_set_style_text_font(s_info, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(s_info, kDim, 0);
    lv_label_set_long_mode(s_info, LV_LABEL_LONG_DOT);
    lv_obj_set_size(s_info, LV_PCT(100), CP_S(12));     // one line: a long one ends in dots, the picture keeps its height
    lv_label_set_text(s_info, "");

    // -- the loop --
    lv_obj_t* tools_row = make_row(s_root, 24);
    s_startBtn = make_marker(tools_row, "START", true);
    s_endBtn = make_marker(tools_row, "END", false);
    make_button(tools_row, 28, LV_SYMBOL_PLAY, play_cb);
    s_loopBtn = make_button(tools_row, 28, LV_SYMBOL_LOOP, loop_cb);
    s_barsBtn = make_button(tools_row, 28, "1b", bars_cb);
    make_button(tools_row, 34, "SAVE", save_cb);
    make_button(tools_row, 33, "NORM", norm_cb);
    make_button(tools_row, 46, "SLICE " LV_SYMBOL_RIGHT, slice_cb);

    auto* st = tools();
    if (st) st->selectInput(st->input());   // the meter runs from the start
    s_wasRecording = false;
    show_song();
    show_transport();
    show_marker_labels();
    show_info();

    if (s_encGroup) lv_group_focus_obj(s_recBtn);
    s_timer = lv_timer_create(tick_cb, kTickMs, nullptr);
    crosspad_gui::Place::set(place);

    if (app) {
        app->setOnBack(back_handler);
        app->setOnShow([](lv_obj_t*) {
            if (s_timer) lv_timer_resume(s_timer);
        });
        app->setOnHide([](lv_obj_t*) {
            if (s_timer) lv_timer_pause(s_timer);
        });
    }
    return s_root;
}

void Recorder_destroy(lv_obj_t* root)
{
    crosspad_gui::Place::clear(place);
    if (s_timer) {
        lv_timer_delete(s_timer);
        s_timer = nullptr;
    }
    /* A take still running is finished and kept; the codec input goes back
     * to what the capture preset had. */
    if (auto* st = tools()) st->releaseInput();
    /* And the engine, if PITCH had it: the kit loads again, so the launcher's
     * pads are the kit's. */
    pitch_release();
    crosspad_gui::nav_group_close(s_overlayGroup);
    s_overlay = nullptr;
    s_root = s_wave = s_inBtn = s_recBtn = s_timeLabel = s_info = nullptr;
    s_progress = s_progressBar = s_progressLabel = nullptr;
    s_meter[0] = s_meter[1] = nullptr;
    s_startBtn = s_endBtn = s_loopBtn = s_barsBtn = nullptr;
    s_syncBtn = s_preBtn = s_fromBtn = s_songLabel = s_trackBtn = s_barBtn = s_arrInfo = nullptr;
    s_setInfo = s_explorer = nullptr;
    s_fxPitchBtn = s_fxModeBtn = s_fxLpBtn = s_fxHpBtn = s_fxNote = s_fxInfo = nullptr;
    s_looping = s_reloop = s_ovPending = s_viewWanted = s_savePending = s_normPending = s_importPending = false;
    s_fxPending = false;
    s_editStart = s_editEnd = Edit::None;
    s_headX = -1;

    crosspad_gui::nav_group_close(s_encGroup);
    if (root) lv_obj_delete_async(root);
}

/* No padLogicName in the registration on purpose: the pads play the kit,
 * which is what a PADS take records, and PITCH pushes core's instrument logic
 * for as long as it holds the engine. */
REGISTER_APP(Recorder, nullptr, "recorder.png",
             Recorder_create, Recorder_destroy,
             nullptr, nullptr, nullptr, 0)
