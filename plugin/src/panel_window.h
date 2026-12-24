// A plain text window for operating the systems before a 3D cockpit exists: alerts, breakers,
// every switch, failures and both CDUs.
#pragma once

#include <functional>
#include <string>
#include <vector>

#include "XPLMDisplay.h"
#include "cj4/registry.h"

namespace cj4::plugin {

class PanelWindow {
  public:
    PanelWindow(Aircraft& aircraft, const Registry& registry);
    ~PanelWindow();
    PanelWindow(const PanelWindow&) = delete;
    PanelWindow& operator=(const PanelWindow&) = delete;

    void toggle();
    bool visible() const;

  private:
    enum class Color { kWhite, kGreen, kCyan, kAmber, kRed, kGrey };
    struct Row {
        std::string text;
        Color color = Color::kWhite;
        /// Called with true for a click in the right half of the window.
        std::function<void(bool right)> click;
    };
    static constexpr int kTabs = 6;

    std::vector<Row> rows() const;
    std::vector<Row> alertRows() const;
    std::vector<Row> breakerRows() const;
    std::vector<Row> variableRows(std::string_view prefix) const;
    std::vector<Row> cduRows(int side) const;
    std::size_t visibleRows(int top, int bottom) const;

    void draw();
    void clicked(int x, int y);
    void scrolled(int clicks);

    static void onDraw(XPLMWindowID id, void* refcon);
    static int onClick(XPLMWindowID id, int x, int y, XPLMMouseStatus status, void* refcon);
    static int onWheel(XPLMWindowID id, int x, int y, int wheel, int clicks, void* refcon);
    static void onKey(XPLMWindowID id, char key, XPLMKeyFlags flags, char virtual_key, void* refcon,
                      int losing_focus);
    static XPLMCursorStatus onCursor(XPLMWindowID id, int x, int y, void* refcon);

    Aircraft& aircraft_;
    const Registry& registry_;
    XPLMWindowID window_ = nullptr;
    int tab_ = 0;
    std::size_t scroll_ = 0;
};

}  // namespace cj4::plugin
