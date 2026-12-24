#include "panel_window.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <exception>

#include "XPLMGraphics.h"
#include "log.h"

namespace cj4::plugin {
namespace {

constexpr int kWidth = 520;
constexpr int kHeight = 560;
constexpr int kRowHeight = 15;
constexpr int kMargin = 10;

constexpr std::array<std::string_view, 6> kTabNames{"ALERTS",   "BREAKERS", "CONTROLS",
                                                    "FAILURES", "CDU 1",    "CDU 2"};

// White, green, cyan, amber, red, grey
constexpr std::array<std::array<float, 3>, 6> kColors{{{1.0F, 1.0F, 1.0F},
                                                       {0.2F, 1.0F, 0.2F},
                                                       {0.2F, 1.0F, 1.0F},
                                                       {1.0F, 0.75F, 0.0F},
                                                       {1.0F, 0.2F, 0.2F},
                                                       {0.7F, 0.7F, 0.7F}}};

struct Bounds {
    int left = 0;
    int top = 0;
    int right = 0;
    int bottom = 0;
};

Bounds bounds(XPLMWindowID window) {
    Bounds b;
    XPLMGetWindowGeometry(window, &b.left, &b.top, &b.right, &b.bottom);
    return b;
}

std::string number(double value) {
    std::array<char, 32> text{};
    std::snprintf(text.data(), text.size(), "%.2f", value);
    return text.data();
}

}  // namespace

PanelWindow::PanelWindow(Aircraft& aircraft, const Registry& registry)
    : aircraft_(aircraft), registry_(registry) {
    int left = 0;
    int top = 0;
    XPLMGetScreenBoundsGlobal(&left, &top, nullptr, nullptr);
    XPLMCreateWindow_t p{};
    p.structSize = sizeof(p);
    p.left = left + 60;
    p.top = top - 80;
    p.right = p.left + kWidth;
    p.bottom = p.top - kHeight;
    p.visible = 0;
    p.drawWindowFunc = onDraw;
    p.handleMouseClickFunc = onClick;
    p.handleKeyFunc = onKey;
    p.handleCursorFunc = onCursor;
    p.handleMouseWheelFunc = onWheel;
    p.handleRightClickFunc = nullptr;
    p.refcon = this;
    p.decorateAsFloatingWindow = xplm_WindowDecorationRoundRectangle;
    p.layer = xplm_WindowLayerFloatingWindows;
    window_ = XPLMCreateWindowEx(&p);
    XPLMSetWindowTitle(window_, "CJ4 systems");
}

PanelWindow::~PanelWindow() {
    if (window_ != nullptr) XPLMDestroyWindow(window_);
}

void PanelWindow::toggle() {
    XPLMSetWindowIsVisible(window_, visible() ? 0 : 1);
}
bool PanelWindow::visible() const {
    return XPLMGetWindowIsVisible(window_) != 0;
}

// --- Contents ----------------------------------------------------------------------------------

std::vector<PanelWindow::Row> PanelWindow::rows() const {
    switch (tab_) {
        case 0:
            return alertRows();
        case 1:
            return breakerRows();
        case 2:
            return variableRows("cj4/control/");
        case 3:
            return variableRows("cj4/fault/");
        default:
            return cduRows(tab_ - 4);
    }
}

std::vector<PanelWindow::Row> PanelWindow::alertRows() const {
    const SystemState& s = aircraft_.state();
    AlertControls& reset = aircraft_.controls().alerts;
    std::vector<Row> list;
    // A click presses the button; the plugin releases momentary buttons after a moment.
    list.push_back({s.alerts.master_warning ? "[MASTER WARNING] click to reset" : "[warning reset]",
                    s.alerts.master_warning ? Color::kRed : Color::kGrey,
                    [&reset](bool) { reset.warning_reset = true; }});
    list.push_back({s.alerts.master_caution ? "[MASTER CAUTION] click to reset" : "[caution reset]",
                    s.alerts.master_caution ? Color::kAmber : Color::kGrey,
                    [&reset](bool) { reset.caution_reset = true; }});
    for (const CasLine& line : s.alerts.lines) {
        const Color color = line.color == AlertColor::kRed     ? Color::kRed
                            : line.color == AlertColor::kAmber ? Color::kAmber
                                                               : Color::kCyan;
        list.push_back({(line.flashing ? "* " : "  ") + line.text, color, nullptr});
    }
    return list;
}

std::vector<PanelWindow::Row> PanelWindow::breakerRows() const {
    std::vector<Row> list;
    for (Breaker& b : aircraft_.breakers().all()) {
        const bool closed = b.closed != 0;
        std::string text = (closed ? "[in ] " : b.tripped != 0 ? "[TRIP] " : "[OUT] ") + b.id;
        text += "  " + b.label + ", " + b.panel + "  " + number(b.amps) + " A of " +
                number(b.rating_amps);
        list.push_back({std::move(text), closed ? Color::kWhite : Color::kAmber,
                        [&b](bool) { b.closed = b.closed != 0 ? 0 : 1; }});
    }
    return list;
}

std::vector<PanelWindow::Row> PanelWindow::variableRows(std::string_view prefix) const {
    std::vector<Row> list;
    for (const Variable& v : registry_.all()) {
        if (v.name.compare(0, prefix.size(), prefix) != 0) continue;
        const double value = v.get();
        const bool whole = v.kind == Variable::Kind::kInteger;
        const std::string shown = whole ? std::to_string(static_cast<int>(value)) : number(value);
        // Left half counts down, right half counts up.
        const double step = whole ? 1.0 : std::max(0.1, std::abs(value) * 0.1);
        list.push_back({"[-] " + v.name.substr(prefix.size()) + " = " + shown + " [+]",
                        value != 0.0 ? Color::kGreen : Color::kWhite,
                        [&v, step](bool right) { v.set(v.get() + (right ? step : -step)); }});
    }
    return list;
}

std::vector<PanelWindow::Row> PanelWindow::cduRows(int side) const {
    Cdu& cdu = aircraft_.cdu(side);
    std::vector<Row> list;
    const auto key = [&](const char* text, CduKey left, CduKey right) {
        list.push_back(
            {text, Color::kGrey, [&cdu, left, right](bool r) { cdu.press(r ? right : left); }});
    };
    const Cdu::Screen screen = cdu.render();
    for (std::size_t i = 0; i < screen.size(); ++i) {
        Row row{screen[i], Color::kGreen, nullptr};
        if (i >= 2 && i <= 12 && i % 2 == 0) {
            const std::size_t line = i / 2 - 1;
            row.click = [&cdu, line](bool right) { cdu.lineSelect(right, line); };
        }
        list.push_back(std::move(row));
    }
    list.push_back({"Click here, then type into the scratch pad", Color::kCyan,
                    [this](bool) { XPLMTakeKeyboardFocus(window_); }});
    key("[ FPLN ]          [ LEGS ]", CduKey::kFpln, CduKey::kLegs);
    key("[ DIR  ]          [ EXEC ]", CduKey::kDir, CduKey::kExec);
    key("[ DEP/ARR ]       [ PERF ]", CduKey::kDepArr, CduKey::kPerf);
    key("[ IDX  ]          [ TUN  ]", CduKey::kIdx, CduKey::kTun);
    key("[ PREV ]          [ NEXT ]", CduKey::kPrev, CduKey::kNext);
    key("[ MSG  ]          [ CLR/DEL ]", CduKey::kMsg, CduKey::kClrDel);
    return list;
}

// --- Drawing and input -------------------------------------------------------------------------

std::size_t PanelWindow::visibleRows(int top, int bottom) const {
    return static_cast<std::size_t>(std::max(1, (top - bottom - 2 * kMargin) / kRowHeight - 1));
}

void PanelWindow::draw() {
    XPLMSetGraphicsState(0, 0, 0, 0, 1, 0, 0);
    const Bounds b = bounds(window_);
    const auto text = [](Color color, int x, int y, const std::string& value) {
        std::array<float, 3> rgb = kColors.at(static_cast<std::size_t>(color));
        XPLMDrawString(rgb.data(), x, y, value.c_str(), nullptr, xplmFont_Basic);
    };
    const int tab_width = (b.right - b.left) / kTabs;
    int y = b.top - kMargin - 8;
    for (int i = 0; i < kTabs; ++i) {
        text(i == tab_ ? Color::kGreen : Color::kGrey, b.left + kMargin + i * tab_width, y,
             std::string(kTabNames.at(static_cast<std::size_t>(i))));
    }
    const std::vector<Row> list = rows();
    const std::size_t last = std::min(list.size(), scroll_ + visibleRows(b.top, b.bottom));
    for (std::size_t i = scroll_; i < last; ++i) {
        y -= kRowHeight;
        text(list[i].color, b.left + kMargin, y, list[i].text);
    }
}

void PanelWindow::clicked(int x, int y) {
    const Bounds b = bounds(window_);
    const int line = (b.top - kMargin + 4 - y) / kRowHeight;
    if (line <= 0) {
        const int width = std::max(1, (b.right - b.left) / kTabs);
        tab_ = std::clamp((x - b.left) / width, 0, kTabs - 1);
        scroll_ = 0;
        return;
    }
    const std::vector<Row> list = rows();
    const std::size_t index = scroll_ + static_cast<std::size_t>(line) - 1;
    if (index < list.size() && list[index].click) list[index].click(x > (b.left + b.right) / 2);
}

void PanelWindow::scrolled(int clicks) {
    const Bounds b = bounds(window_);
    const std::size_t shown = visibleRows(b.top, b.bottom);
    const std::size_t total = rows().size();
    const auto most = static_cast<long>(total > shown ? total - shown : 0);
    scroll_ =
        static_cast<std::size_t>(std::clamp(static_cast<long>(scroll_) - 3L * clicks, 0L, most));
}

void PanelWindow::onDraw(XPLMWindowID /*id*/, void* refcon) {
    try {
        static_cast<PanelWindow*>(refcon)->draw();
    } catch (const std::exception& e) {
        log(std::string("window: ") + e.what());
    }
}

int PanelWindow::onClick(XPLMWindowID /*id*/, int x, int y, XPLMMouseStatus status, void* refcon) {
    if (status != xplm_MouseDown) return 1;
    try {
        static_cast<PanelWindow*>(refcon)->clicked(x, y);
    } catch (const std::exception& e) {
        log(std::string("window: ") + e.what());
    }
    return 1;
}

int PanelWindow::onWheel(XPLMWindowID /*id*/, int /*x*/, int /*y*/, int /*wheel*/, int clicks,
                         void* refcon) {
    try {
        static_cast<PanelWindow*>(refcon)->scrolled(clicks);
    } catch (const std::exception& e) {
        log(std::string("window: ") + e.what());
    }
    return 1;
}

void PanelWindow::onKey(XPLMWindowID /*id*/, char key, XPLMKeyFlags flags, char /*virtual_key*/,
                        void* refcon, int losing_focus) {
    auto& self = *static_cast<PanelWindow*>(refcon);
    if (losing_focus != 0 || (flags & xplm_DownFlag) == 0 || self.tab_ < 4) return;
    Cdu& cdu = self.aircraft_.cdu(self.tab_ - 4);
    if (key == '\b' || key == 127) {
        cdu.press(CduKey::kClrDel);
    } else if (key == '\r' || key == '\n' || key == 27) {
        XPLMTakeKeyboardFocus(nullptr);
    } else {
        cdu.type(key >= 'a' && key <= 'z' ? static_cast<char>(key - 'a' + 'A') : key);
    }
}

XPLMCursorStatus PanelWindow::onCursor(XPLMWindowID /*id*/, int /*x*/, int /*y*/,
                                       void* /*refcon*/) {
    return xplm_CursorDefault;
}

}  // namespace cj4::plugin
