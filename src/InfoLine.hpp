// SPDX-License-Identifier: GPL-3.0-or-later
/// The info line: the one line under the waveform that says what to do next.
///
/// It is a single-line label that ends a text it has no room for in dots, so
/// a sentence that is too long loses its last words -- the ones that say what
/// to press. Every sentence the line can show is listed here, and
/// tests/test_info_line.cpp measures each of them in the line's font: a new
/// one that does not fit fails `ctest` instead of reaching a board.
///
/// A file name can be any length, so a line that carries one puts it through
/// with_name(), which shortens the name in its middle until the words after
/// it are back on the line.
#pragma once

#include "lvgl.h"

#include <cstdint>
#include <string>

namespace recorder_info {

/// The width the sentences are written for. The board's line is 310 px (the
/// 320 px screen less the screen's 5 px padding on each side); the PC
/// simulator draws the screen 4 px narrower.
constexpr int32_t kWidth = 306;

inline const lv_font_t* font() { return &lv_font_montserrat_10; }

/// True when @p text stays on one line of @p width px. It is the label's own
/// test: LV_LABEL_LONG_DOT puts the dots in a text that would wrap.
/// (lv_text_get_size: public with this signature on LVGL 9.3 and 9.4+.)
inline bool fits(const char* text, int32_t width = kWidth)
{
    lv_point_t one, wrapped;
    lv_text_get_size(&one, text, font(), 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    lv_text_get_size(&wrapped, text, font(), 0, 0, width, LV_TEXT_FLAG_NONE);
    return wrapped.y <= one.y;
}

/// Where a line's file name goes: with_name() puts it in place of this.
constexpr char kNameMark[] = "{}";

/// @p line with @p name in place of its "{}". A name the line has no room for
/// keeps its start and its end with ".." between ("rec_001_p+3..00.wav"), so
/// what follows it is still read. A line with no "{}" comes back as it is.
inline std::string with_name(const std::string& line, const std::string& name, int32_t width = kWidth)
{
    const size_t at = line.find(kNameMark);
    if (at == std::string::npos) return line;
    const std::string before = line.substr(0, at);
    const std::string after = line.substr(at + sizeof(kNameMark) - 1);
    std::string out = before + name + after;
    if (fits(out.c_str(), width)) return out;
    /* One character less at a time; the end keeps a third of what is left
     * (at most 8: ".wav" and the take's number). */
    constexpr size_t kLeast = 6;
    for (size_t keep = name.size() > 2 ? name.size() - 2 : 0; keep >= kLeast; --keep) {
        const size_t tail = keep / 3 < 8 ? keep / 3 : 8;
        out = before + name.substr(0, keep - tail) + ".." + name.substr(name.size() - tail) + after;
        if (fits(out.c_str(), width)) break;
    }
    return out;   // still too long with 6 characters of the name: the label's dots do the rest
}

// ── the sentences ──────────────────────────────────────────────────────────
// X(name, text): said as it is.
#define RECORDER_INFO_FIXED(X)                                                              \
    X(kPick,            "Pick an input and press REC -- or FILES for a saved take.")        \
    X(kNoInstruments,   "No instrument engine on this build.")                              \
    X(kPitchNeedsOne,   "Open an instrument in Pitch Play first -- PITCH records it.")      \
    X(kEngineBusy,      "The engine is busy -- try again.")                                 \
    X(kPadsPlayIt,      "The pads play it -- REC records what they play.")                  \
    X(kInstrumentFail,  "Could not load that instrument.")                                  \
    X(kUsbNeedsAudio,   "USB records the computer -- set Settings -> USB to audio.")        \
    X(kSongNotOpen,     "The song is not open yet -- is the card in?")                      \
    X(kSongEmpty,       "SYNC: the song is empty -- make a beat in Arrange first.")         \
    X(kCannotRecord,    "Cannot record now.")                                               \
    X(kPreNeedsSync,    "PRE counts in before the song: turn SYNC on.")                     \
    X(kSavingLoop,      "Saving the loop ...")                                              \
    X(kNormalizing,     "Normalizing the take ...")                                         \
    X(kNormBusy,        "The card is busy -- press NORM again.")                            \
    X(kNothingCameIn,   "Nothing came in -- check the input.")                              \
    X(kAutoTrim,        "Auto trim: the markers are on the take.")                          \
    X(kAlreadyLoud,     "Already at -0.3 dB -- nothing to raise.")                          \
    X(kNotInSong,       "Not put in the song: the card did not take it.")                   \
    X(kIntoSong,        "Putting it in the song ...")                                       \
    X(kSongBusy,        "The song is busy -- try again.")                                   \
    X(kApplyingFx,      "Applying the FX ...")                                              \
    X(kNeedsTake,       "Record a take, or pick one with FILES, first.")                    \
    X(kNoSongs,         "No songs on this board.")                                          \
    /* said before the engine's own reason, whatever its length */                          \
    X(kNotOpened,       "Not opened: ")                                                     \
    X(kTakeFailed,      "The take failed: ")                                                \
    X(kNotSaved,        "Not saved: ")                                                      \
    X(kNotNormalized,   "Not normalized: ")                                                 \
    X(kFxNotApplied,    "FX not applied: ")

// F(name, format, the widest arguments it is given): numbers go in with
// snprintf, then a "{}" takes the file name through with_name().
#define RECORDER_INFO_FORMATS(F)                                                            \
    F(kNotOpenedWav,    "Not opened: {} -- 16-bit WAV only.")                               \
    F(kReading,         "{}  reading ...")                                                  \
    F(kBlock,           "T%u bar %u | {} | marked %.2f s | ARR puts it back", 8u, 128u, 12.34) \
    F(kTakeWithSong,    "{}  %.2f s | song from bar %u | marked %.2f s", 12.34, 128u, 12.34) \
    F(kTake,            "{}  %.2f s | loop %.3f s = %.1f BPM as %u bar%s", 12.34, 12.345, 120.0, 8u, "s") \
    F(kLoadingInst,     "Loading {} ...")                                                   \
    F(kSavedLoop,       "Saved the loop as {}")                                             \
    F(kNormTrack,       "Normalized to -0.3 dB -- track %u plays it now.", 8u)              \
    F(kNormFile,        "Normalized to -0.3 dB: {}")                                        \
    F(kNormalizingPct,  "Normalizing the take ... %u%%", 100u)                              \
    F(kApplyingFxPct,   "Applying the FX ... %u%%", 100u)                                   \
    F(kIntoSongPct,     "Putting it in the song ... %u%%", 100u)                            \
    F(kOnTrack,         "On track %u from bar %u -- Arrange plays it with the beat.", 8u, 999u) \
    F(kFxTrack,         "FX on -- track %u plays it now.", 8u)                              \
    F(kFxFile,          "FX on: {}")

#define RECORDER_INFO_DECLARE(name, text, ...) inline constexpr char name[] = text;
RECORDER_INFO_FIXED(RECORDER_INFO_DECLARE)
RECORDER_INFO_FORMATS(RECORDER_INFO_DECLARE)
#undef RECORDER_INFO_DECLARE

}  // namespace recorder_info
