// Control display unit: the keypad and pages that drive the FMS (PTM 16-20 to 16-39).
#pragma once

#include <array>
#include <string>
#include <string_view>

#include "cj4/fms.h"
#include "cj4/state.h"

namespace cj4 {

enum class CduKey : int {
    kMsg,
    kDir,
    kFpln,
    kLegs,
    kDepArr,
    kPerf,
    kIdx,
    kTun,
    kExec,
    kPrev,
    kNext,
    kClrDel
};

class Cdu {
  public:
    static constexpr std::size_t kRows = 14;
    static constexpr std::size_t kColumns = 24;
    static constexpr std::size_t kLineKeys = 6;
    using Screen = std::array<std::string, kRows>;

    /// `radios` is the part of the shared state that the TUNE page writes.
    Cdu(Fms& fms, SystemState& state, int side);

    void press(CduKey key);
    /// Letters, digits, '.', '/' and '-' (the +/- key).
    void type(char character);
    void type(std::string_view text);
    /// Line select key: `right` for the right-hand column, `row` 0 to 5 from the top.
    void lineSelect(bool right, std::size_t row);
    /// Clears the whole scratch pad, as holding CLR DEL does.
    void clear() { scratch_.clear(); }
    Screen render() const;
    const std::string& scratch() const { return scratch_; }

  private:
    enum class Page {
        kStatus,
        kPosInit,
        kFpln,
        kLegs,
        kDirect,
        kDepArr,
        kPerfInit,
        kIndex,
        kTune,
        kProgress,
        kHold,
        kMessage
    };

    bool powered() const;
    void show(Page page);
    /// Clears the scratch pad on success or shows the error in it.
    void finish(const std::string& error);
    std::string take();

    void selectStatus(bool right, std::size_t row);
    void selectPosInit(bool right, std::size_t row);
    void selectFpln(bool right, std::size_t row);
    void selectLegs(bool right, std::size_t row);
    void selectDirect(bool right, std::size_t row);
    void selectDepArr(bool right, std::size_t row);
    void selectPerf(bool right, std::size_t row);
    void selectIndex(bool right, std::size_t row);
    void selectTune(bool right, std::size_t row);
    void selectHold(bool right, std::size_t row);

    void drawStatus(Screen& s) const;
    void drawPosInit(Screen& s) const;
    void drawFpln(Screen& s) const;
    void drawLegs(Screen& s) const;
    void drawDirect(Screen& s) const;
    void drawDepArr(Screen& s) const;
    void drawPerf(Screen& s) const;
    void drawIndex(Screen& s) const;
    void drawTune(Screen& s) const;
    void drawProgress(Screen& s) const;
    void drawHold(Screen& s) const;
    void drawMessage(Screen& s) const;

    std::size_t firstLeg() const;
    std::string planTitle(std::string_view name) const;
    double fuelLb() const;

    Fms& fms_;
    SystemState& state_;
    std::size_t side_;
    Page page_ = Page::kStatus;
    std::size_t subpage_ = 0;
    std::string scratch_;
    bool delete_armed_ = false;
    bool error_shown_ = false;
};

}  // namespace cj4
