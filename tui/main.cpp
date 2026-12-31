// jbc_tui: the soldering station's remote, on RTXUI (https://github.com/ArthurSonzogni/RTXUI). It
// speaks remote/Protocol.hpp to the station over the probe (the socket uc_log_printer opens for
// the firmware's "control" duplex channel: `just log` in another terminal) or over SERCOM1's UART on
// the debug pins (a USB serial adapter on PA18/PA19), shows what the station reports - the tip
// against its setpoint, the heater's duty, the state machine, the safety latch, diagnostics, what a
// fault can mean - sets the tunables (remote/Tunables.hpp) and, on its debug page, drives the outputs by
// hand (ForceOutputs).
//
//   jbc_tui                                   the running printer's duplex.0.sock (this tree)
//   jbc_tui <duplex.0.sock | /dev/ttyUSB0> [baud=115200]
//   jbc_tui --dump [path] [until=REGEX ...] [defaults] [set=INDEX:VALUE ...] [store] [force=NAME:0|1,...[@MS]]
//                  [release] [cal=default|raw:Q15,OFFSET|COUNT@DEGC,COUNT@DEGC] [for=SECONDS]
//   jbc_tui --render [path] [WxH] [until=REGEX | shows=REGEX | keys=TEXT | click=TEXT ...] [for=SECONDS]
//
// --dump: no screen. Each report is printed as one line (Model::dumpLine); `set=` sends a SetTunable
// once the station's Tunables are there (seq 100, 101, ...), `defaults` a ResetTunables before
// them, `store` a StoreTunables after them (`defaults store`: the defaults into the flash, as F F);
// `force=` sends a ForceOutputs right after the link is up (names: Model.hpp outputNames, e.g.
// force=tip1Sw:0,tipComSw:1@3000; hold 2000 ms without @, at most 10 s - the station releases them by itself),
// `release` one with mask 0; `cal=` a SetCalibration once the link is up (seq 300; the station uses and stores it at once,
// in its own record - Model.hpp parseCalibration has the forms: `default`, `raw:Q15,OFFSET` as typed, or two points
// `COUNT@DEGC,COUNT@DEGC` of the calibration run, plans/jbc_measurement_control/run_sheet.md);
// `until=` waits for a line matching it (in order, each after the one before); `for=` stops after that long (without until= and for=: two seconds). Exit 0:
// every until= matched (or the time ran out without one asked for); 1: no link; 2: a bad argument;
// 3: an until= did not match in time.
//
// --render: the real screen, headless, against the live link, after the steps in the order given (render() below).
//
// The screen (Views.hpp, Theme.hpp: the uc_log window's look): a tab bar (Station, the DEBUG page), the station's
// cards and the keys line - every key is also a click: a tunable row marks it and a click on the marked one opens its
// dialog (Cancel / Set), buttons step it, store, reset; the graph's window, Clear counters, Refresh and Quit are
// buttons, each key hint in the bottom line a click. Keys: up/down pick a tunable, left/right step it, [ ] by ten,
// Enter types a value (the dialog), d its default, R R every tunable but the solder temperature back to its default
// (RAM), s stores them all in the station's flash (a change is RAM only until then: ● marks it), F F both - the
// defaults into the flash, for a stored bad set; c clears the counters, g asks for everything, 1-4 the graph's window,
// Tab the other page, q quits. The debug page (Tab): up/down pick an output, Space or Enter toggles it, Backspace
// frees it, a releases all, Escape or Tab leaves (releasing all); the mouse wheel moves the mark on both pages.
//
// Frames are paced (Pacer.hpp: at most 30 a second, a key or a click at once): the link thread hands each report to an
// inbox, the frame takes them all. JBC_TUI_STATS=1 prints the UI thread's cost when the tui ends.
#include "Link.hpp"
#include "Model.hpp"
#include "Pacer.hpp"
#include "Plot.hpp"
#include "Views.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <format>
#include <memory>
#include <mutex>
#include <optional>
#include <regex>
#include <rtxui/rtxui.hpp>
#include <string>
#include <string_view>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <variant>
#include <vector>

namespace {

using namespace std::chrono_literals;

/// Where this tree's printers put their sockets (tui/CMakeLists.txt; $JBC_RTT_LOG_DIR overrides it).
std::filesystem::path rttLogDir() {
    if(char const* dir = std::getenv("JBC_RTT_LOG_DIR")) { return dir; }
    return TUI_RTT_LOG_DIR;
}

/// The link's path as the bar shows it: its tail, "…" in front past 32 bytes.
std::string barPath(std::string const& path) {
    constexpr std::size_t maxBytes = 32;
    if(path.size() <= maxBytes) { return path; }
    auto cut = path.size() - maxBytes;
    while(cut < path.size() && (static_cast<unsigned char>(path[cut]) & 0xC0U) == 0x80U) { ++cut; }
    return "…" + path.substr(cut);
}

/// The graph's windows: 1..4.
constexpr std::array<std::pair<std::size_t, char const*>, 4> windows{
  {{150, "15 s"}, {300, "30 s"}, {600, "1 min"}, {1'200, "2 min"}}
};

std::string css(std::uint8_t r,
                std::uint8_t g,
                std::uint8_t b) {
    // the KTD2026's currents are small numbers (1..10 here): scaled up to something visible
    auto const up
      = [](std::uint8_t v) { return std::to_string(v == 0 ? 40 : std::min(255, 90 + v * 16)); };
    if((r | g | b) == 0) { return "rgb(40, 40, 40)"; }
    return "rgb(" + up(r) + ", " + up(g) + ", " + up(b) + ")";
}

std::string clock(std::uint64_t seconds) {
    return std::format("{:02}:{:02}:{:02}", seconds / 3600, seconds / 60 % 60, seconds % 60);
}

double threadCpuSeconds() {
    timespec ts{};
    ::clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

/// The terminal's size in cells (none under a pipe).
std::optional<std::pair<std::size_t,
                        std::size_t>>
terminalCells() {
    if(winsize ws{}; ::ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) == 0 && ws.ws_col != 0) {
        return std::pair<std::size_t, std::size_t>{ws.ws_col, ws.ws_row};
    }
    return std::nullopt;
}

namespace Html {
    inline constexpr char app[] = R"html(
<div class="app">
  <top-bar/>
  <tab-bar/>
  <if condition="{onStation}"><div class="body"><div class="left"><iron-card/><tools-card/><chart-card/></div><div class="right"><tune-card/><if condition="{showSuspects}"><suspects-station/></if><events-card/><diag-card/></div></div></if>
  <else><div class="body"><div class="left"><outputs-card/></div><div class="right"><current-card/><suspects-debug/></div></div></else>
  <key-line/>
  <value-dialog/>
</div>
<style>
  self { display: block; width: 100%; height: 100%; white-space: pre-wrap; }
  .app { display: flex; flex-direction: column; height: 100%; background-color: var(--bg); color: var(--text); }
  .body { display: flex; flex-grow: 1; min-height: 0; width: 100%; padding: 0 1; overflow: hidden; }
  .left { display: flex; flex-direction: column; flex-grow: 1; flex-shrink: 1; min-width: 0; overflow: hidden;
          margin-right: 1; }
  .right { display: flex; flex-direction: column; width: 60; flex-shrink: 0; overflow: hidden; }
)html";
}   // namespace Html

/// What a key and a click do: one command each.
enum class Cmd : std::uint8_t {
    none,
    up,
    down,
    stepDown,
    stepUp,
    stepDown10,
    stepUp10,
    edit,
    toDefault,
    defaults,
    factory,
    store,
    clear,
    get,
    window1,
    window2,
    window3,
    window4,
    graph1,
    graph2,
    graph3,
    graph4,
    armsView,
    nextPage,
    quit,
    toggle,
    free,
    releaseAll,
    back,
};

struct KeyHint {
    char const* key;
    char const* text;
    Cmd         cmd;   // none: a hint only (not one command)
};

constexpr std::array stationKeys{
  KeyHint{    "↑↓",     "pick",      Cmd::none},
  KeyHint{"←→ [ ]",     "step",      Cmd::none},
  KeyHint{ "Enter",     "set…",      Cmd::edit},
  KeyHint{     "d",  "default", Cmd::toDefault},
  KeyHint{   "R R", "defaults",  Cmd::defaults},
  KeyHint{     "s",    "store",     Cmd::store},
  KeyHint{   "F F",  "→ flash",   Cmd::factory},
  KeyHint{   "1-4",   "window",      Cmd::none},
  KeyHint{   "5-8",   "graphs",      Cmd::none},
  KeyHint{     "v",      "A|B",  Cmd::armsView},
  KeyHint{   "Tab",    "debug",  Cmd::nextPage},
  KeyHint{     "q",     "quit",      Cmd::quit},
};

constexpr std::array debugKeys{
  KeyHint{     "↑↓",            "pick",       Cmd::none},
  KeyHint{  "Space",          "toggle",     Cmd::toggle},
  KeyHint{   "Bksp",            "free",       Cmd::free},
  KeyHint{      "a",     "release all", Cmd::releaseAll},
  KeyHint{"Esc Tab", "back (releases)",       Cmd::back},
  KeyHint{      "g",         "refresh",        Cmd::get},
  KeyHint{      "q",            "quit",       Cmd::quit},
};

/// The tunable editor's buttons and the store buttons, by index.
constexpr std::array editCmds{Cmd::stepDown,
                              Cmd::stepUp,
                              Cmd::stepDown10,
                              Cmd::stepUp10,
                              Cmd::edit,
                              Cmd::toDefault};
constexpr std::array storeCmds{Cmd::store, Cmd::defaults, Cmd::factory};

class StationApp : public rtxui::Component<StationApp> {
public:
    rtxui::Ref<Tui::View::TopBar>       top{rtxui::Ref<Tui::View::TopBar>::New()};
    rtxui::Ref<Tui::View::TabBar>       tabs{rtxui::Ref<Tui::View::TabBar>::New()};
    rtxui::Ref<Tui::View::IronCard>     iron{rtxui::Ref<Tui::View::IronCard>::New()};
    rtxui::Ref<Tui::View::ToolsCard>    tools{rtxui::Ref<Tui::View::ToolsCard>::New()};
    rtxui::Ref<Tui::View::EventsCard>   events{rtxui::Ref<Tui::View::EventsCard>::New()};
    rtxui::Ref<Tui::View::ChartCard>    chart{rtxui::Ref<Tui::View::ChartCard>::New()};
    rtxui::Ref<Tui::View::TuneCard>     tune{rtxui::Ref<Tui::View::TuneCard>::New()};
    rtxui::Ref<Tui::View::TextCard>     diag{rtxui::Ref<Tui::View::TextCard>::New()};
    rtxui::Ref<Tui::View::SuspectsCard> suspectsStation{rtxui::Ref<Tui::View::SuspectsCard>::New()};
    rtxui::Ref<Tui::View::SuspectsCard> suspectsDebug{rtxui::Ref<Tui::View::SuspectsCard>::New()};
    rtxui::Ref<Tui::View::OutputsCard>  outputs{rtxui::Ref<Tui::View::OutputsCard>::New()};
    rtxui::Ref<Tui::View::TextCard>     current{rtxui::Ref<Tui::View::TextCard>::New()};
    rtxui::Ref<Tui::View::KeyLine>      keys{rtxui::Ref<Tui::View::KeyLine>::New()};
    rtxui::Ref<Tui::View::ValueDialog>  dialog{rtxui::Ref<Tui::View::ValueDialog>::New()};

    bool onStation{true};
    bool showSuspects{false};

    std::string_view view{Tui::Look::viewOf<Html::app, Tui::Look::styleEnd>};

    StationApp() {
        auto const child = [this](char const* tag, auto const& c) {
            Import(tag,
                   rtxui::ComponentFactory{[c] { return rtxui::Ref<rtxui::ComponentBase>{c}; }});
        };
        child("top-bar", top);
        child("tab-bar", tabs);
        child("iron-card", iron);
        child("tools-card", tools);
        child("events-card", events);
        child("chart-card", chart);
        child("tune-card", tune);
        child("diag-card", diag);
        child("suspects-station", suspectsStation);
        child("suspects-debug", suspectsDebug);
        child("outputs-card", outputs);
        child("current-card", current);
        child("key-line", keys);
        child("value-dialog", dialog);
        Import("onStation", &StationApp::onStation);
        Import("showSuspects", &StationApp::showSuspects);

        // what a click runs (on the UI thread, inside OnEvent): the same as its key
        tabs->picked  = [this](std::size_t i) { act(i == 0 ? Cmd::back : Cmd::nextPage, i == 0); };
        tabs->pressed = [this](std::size_t i) { act(i == 0 ? Cmd::get : Cmd::quit); };
        chart->picked = [this](std::size_t i) {
            if(i < windows.size()) {
                act(static_cast<Cmd>(static_cast<std::size_t>(Cmd::window1) + i));
            }
        };
        chart->toggled = [this](std::size_t i) {
            if(i < Tui::graphs.size()) {
                act(static_cast<Cmd>(static_cast<std::size_t>(Cmd::graph1) + i));
            } else {
                act(Cmd::armsView);
            }
        };
        tools->picked = [this](std::size_t i) { pickSelection(static_cast<std::uint8_t>(i + 1)); };
        tune->picked  = [this](std::size_t i) { pickTunable(i); };
        tune->edited  = [this](std::size_t i) {
            if(i < editCmds.size()) { act(editCmds[i]); }
        };
        tune->stored = [this](std::size_t i) {
            if(i < storeCmds.size()) { act(storeCmds[i]); }
        };
        diag->pressed    = [this](std::size_t) { act(Cmd::clear); };
        outputs->picked  = [this](std::size_t i) { pickOutput(i); };
        outputs->toggled = [this](std::size_t i) {
            selectedOutput_ = std::min(i, Tui::outputNames.size() - 1);
            act(Cmd::toggle);
        };
        outputs->freed = [this](std::size_t i) {
            selectedOutput_ = std::min(i, Tui::outputNames.size() - 1);
            act(Cmd::free);
        };
        outputs->pressed = [this](std::size_t i) { act(i == 0 ? Cmd::releaseAll : Cmd::back); };
        keys->run        = [this](std::size_t i) {
            auto const cmd = onStation ? (i < stationKeys.size() ? stationKeys[i].cmd : Cmd::none)
                                       : (i < debugKeys.size() ? debugKeys[i].cmd : Cmd::none);
            act(cmd);
        };
        dialog->picked = [this](std::size_t i) {
            if(i < choices_.size()) { dialog->query = choices_[i]; }
        };
        dialog->pressed = [this](std::size_t i) {
            if(i == 1) {
                acceptDialog();
            } else {
                dialog->open = false;
            }
        };
        dialog->closed = [this] { dialog->open = false; };

        diag->legend   = "DIAGNOSTICS";
        diag->hasTools = true;
        diag->tools    = {
          Tui::View::Chip{"danger", "Clear counters ", "c"}
        };
        diag->note        = "link counters and the longest turn";
        current->legend   = "HEATER CURRENT";
        current->note     = "at each mains half-cycle's peak (U18 ACS725)";
        current->hasTools = true;
        tabs->tools       = {
          Tui::View::Chip{      "", "Refresh ", "g"},
          Tui::View::Chip{"danger",    "Quit ", "q"}
        };
        outputs->tools = {
          Tui::View::Chip{"go",         "Release all ",   "a"},
          Tui::View::Chip{  "", "Back to the station ", "Esc"}
        };
        refreshAll(Tui::Clock::now());
    }

    StationApp(StationApp const&)            = delete;
    StationApp& operator=(StationApp const&) = delete;

    /// The link first: its thread hands reports to the inbox until it has stopped.
    ~StationApp() override { link_.reset(); }

    /// Starts the link. `screen`: the real screen (frames paced by posted tasks); none: headless - the caller calls
    /// pump() (a HeadlessScreen runs posted tasks only while it has input).
    void connect(std::string    path,
                 unsigned       baud,
                 rtxui::Screen* screen) {
        screen_ = screen;
        link_   = std::make_unique<Host::Link>(
          std::move(path),
          rttLogDir(),
          baud,
          [this](Protocol::Report const& r) { deliver(Incoming{r}); },
          [this](Host::LinkEvent e, std::string const& p) {
              deliver(Incoming{
                LinkChange{e, p}
              });
          });
        if(screen_ != nullptr) {
            started_    = Tui::Clock::now();
            startedCpu_ = threadCpuSeconds();
            tick();
        }
    }

    /// Every report as --dump prints it, kept for --render's until= (from the link's thread).
    void tapLines() { tapping_ = true; }

    [[nodiscard]] std::vector<std::string> lines() {
        std::scoped_lock const lock{inboxMutex_};
        return tapped_;
    }

    void setSize(std::size_t columns,
                 std::size_t rows) {
        if(columns == columns_ && rows == rows_) { return; }
        columns_    = columns;
        rows_       = rows;
        chartDirty_ = true;
    }

    /// A frame's work, headless: the inbox, the keepalive, the cards.
    void pump() { frame(Tui::Clock::now()); }

    /// Before the tui ends (however its loop ended - q, Escape, Ctrl+C): nothing stays forced.
    void shutdown() {
        sendHand(model_.handRelease(Tui::Clock::now(), "quit"));
        if(std::getenv("JBC_TUI_STATS") != nullptr && screen_ != nullptr) {
            auto const secs = std::chrono::duration<double>(Tui::Clock::now() - started_).count();
            auto const cpu  = threadCpuSeconds() - startedCpu_;
            std::fprintf(stderr,
                         "jbc_tui: %.1f s, UI thread %.1f %% of a core; %zu reports (%.0f/s), %zu "
                         "wakes, %zu frames "
                         "(%.1f/s), %.3f ms per frame in frame(), %zu inputs\n",
                         secs,
                         cpu * 100.0 / secs,
                         reports_,
                         static_cast<double>(reports_) / secs,
                         wakes_,
                         frames_,
                         static_cast<double>(frames_) / secs,
                         frames_ == 0 ? 0.0 : frameSeconds_ * 1000.0 / static_cast<double>(frames_),
                         inputs_);
        }
    }

    [[nodiscard]] Tui::Model const& model() const { return model_; }

    bool OnEvent(rtxui::Event event) override {
        if(auto const size = event.get_if<rtxui::Event::Resized>()) {
            setSize(static_cast<std::size_t>(std::max(0, size->width())),
                    static_cast<std::size_t>(std::max(0, size->height())));
            refreshAll(Tui::Clock::now());
            return Component<StationApp>::OnEvent(event);
        }
        using K        = rtxui::Event::Keyboard;
        auto const key = event.get_if<K>();
        if(key && key->motion() == K::Released) { return key->special() == K::Escape; }
        if(dialog->open) { return dialogEvent(event); }
        if(key) {
            // Ctrl and Alt chords go on (Ctrl+C ends the loop; main releases what is forced then)
            if(key->modifier().ctrl() || key->modifier().alt()) {
                return Component<StationApp>::OnEvent(event);
            }
            act(commandFor(*key));
            // every other key is the App's: an unmapped one must not press the button a click focused (Space,
            // Enter) or move the focus (arrows, h j k l), nor end the loop (Escape)
            return true;
        }
        if(auto const m = event.get_if<rtxui::Event::Mouse>()) {
            using M = rtxui::Event::Mouse;
            if(m->button() == M::WheelUp || m->button() == M::WheelDown) {
                act(m->button() == M::WheelUp ? Cmd::up : Cmd::down);
                return true;
            }
            if(m->motion() == M::Pressed) { ++inputs_; }
        }
        // the tabs, the rows, the buttons, the hints: their own onclick (act() through the callbacks)
        return Component<StationApp>::OnEvent(event);
    }

private:
    struct LinkChange {
        Host::LinkEvent event;
        std::string     path;
    };

    using Incoming = std::variant<Protocol::Report, LinkChange>;

    enum class Page : std::uint8_t { station, debug };

    /// A two-step action waiting for its second press (key or button); any other action disarms it.
    enum class Armed : std::uint8_t { none, defaults, factory };

    // what changed since the last frame: the cards to fill again
    enum Dirty : unsigned {
        dirtyLink        = 1U << 0,
        dirtyStatus      = 1U << 1,
        dirtyTelemetry   = 1U << 2,
        dirtyDiagnostics = 1U << 3,
        dirtyTunables    = 1U << 4,
        dirtyAck         = 1U << 5,
        dirtyTick        = 1U << 6,
        dirtyTools       = 1U << 7,
        dirtyAll         = 0xFFU,
    };

    // -- the link, the inbox and the frames ---------------------------------------------------------------------

    /// From the link's thread: into the inbox, and a frame asked for (paced).
    void deliver(Incoming item) {
        {
            std::scoped_lock const lock{inboxMutex_};
            if(tapping_) {
                if(auto const* r = std::get_if<Protocol::Report>(&item)) {
                    tapped_.push_back(Tui::Model::dumpLine(*r));
                } else {
                    auto const& c = std::get<LinkChange>(item);
                    tapped_.push_back(std::string{"link "}
                                      + (c.event == Host::LinkEvent::up        ? "up "
                                         : c.event == Host::LinkEvent::missing ? "missing "
                                                                               : "refused ")
                                      + c.path);
                }
            }
            inbox_.push_back(std::move(item));
        }
        requestFrame();
    }

    void requestFrame() {
        if(screen_ == nullptr || !pacer_.request()) { return; }
        auto const delay = pacer_.delay(Tui::Pacer::Clock::now());
        if(delay > Tui::Pacer::Duration::zero()) {
            rtxui::PostDelayedTask([this] { wake(); },
                                   std::chrono::ceil<std::chrono::milliseconds>(delay));
        } else {
            rtxui::PostTask([this] { wake(); });
        }
    }

    /// The posted wake-up: a frame now, or once the interval since the last one passed.
    void wake() {
        ++wakes_;
        auto const now   = Tui::Pacer::Clock::now();
        auto const delay = pacer_.delay(now);
        if(delay > Tui::Pacer::Duration::zero()) {
            rtxui::PostDelayedTask([this] { wake(); },
                                   std::chrono::ceil<std::chrono::milliseconds>(delay));
            return;
        }
        pacer_.begin(now);
        frame(now);
        ++frames_;
        frameSeconds_ += std::chrono::duration<double>(Tui::Pacer::Clock::now() - now).count();
    }

    /// Four times a second: the link's state ages without a report to say so, the keepalive is due, the terminal
    /// may have another size (RTXUI 0.1.4 sends no Resized: kvasir-printer rtxui-traps.md).
    void tick() {
        if(auto const cells = terminalCells()) { setSize(cells->first, cells->second); }
        dirty_ |= dirtyTick;
        requestFrame();
        rtxui::PostDelayedTask([this] { tick(); }, 250ms);
    }

    /// One paced frame: every report the link handed over, the keepalive, the cards whose inputs changed.
    void frame(Tui::TimePoint now) {
        std::vector<Incoming> got;
        {
            std::scoped_lock const lock{inboxMutex_};
            got.swap(inbox_);
        }
        for(auto const& item : got) {
            if(auto const* r = std::get_if<Protocol::Report>(&item)) {
                ++reports_;
                model_.apply(*r, now);
                dirty_ |= std::visit(
                  [](auto const& x) -> unsigned {
                      using T = std::decay_t<decltype(x)>;
                      if constexpr(std::is_same_v<T, Protocol::Telemetry>) {
                          return dirtyTelemetry;
                      }
                      if constexpr(std::is_same_v<T, Protocol::Status>) { return dirtyStatus; }
                      if constexpr(std::is_same_v<T, Protocol::Diagnostics>) {
                          return dirtyDiagnostics;
                      }
                      if constexpr(std::is_same_v<T, Protocol::Tunables>) { return dirtyTunables; }
                      if constexpr(std::is_same_v<T, Protocol::Ack>) { return dirtyAck; }
                      if constexpr(std::is_same_v<T, Protocol::Tools>) { return dirtyTools; }
                      return dirtyDiagnostics;   // TipCalibration: a diagnostics row
                  },
                  *r);
                if(std::holds_alternative<Protocol::Telemetry>(*r)) { chartDirty_ = true; }
            } else {
                auto const& c = std::get<LinkChange>(item);
                switch(c.event) {
                case Host::LinkEvent::missing: model_.linkMissing(c.path); break;
                case Host::LinkEvent::refused: model_.linkRefused(c.path); break;
                case Host::LinkEvent::up:      model_.linkUp(c.path, now); break;
                }
                dirty_ |= dirtyLink;
            }
        }
        if(auto const keep = model_.handDue(now)) {
            sendHand(keep);
            dirty_ |= dirtyAck;
        }
        refresh(dirty_, now);
        dirty_ = 0;
    }

    // -- commands -----------------------------------------------------------------------------------------------

    [[nodiscard]] Cmd commandFor(rtxui::Event::Keyboard const& key) const {
        using K        = rtxui::Event::Keyboard;
        auto const cp  = key.codepoint();
        bool const dbg = !onStation;
        switch(key.special()) {
        case K::ArrowUp:    return Cmd::up;
        case K::ArrowDown:  return Cmd::down;
        case K::ArrowLeft:  return dbg ? Cmd::none : Cmd::stepDown;
        case K::ArrowRight: return dbg ? Cmd::none : Cmd::stepUp;
        case K::Return:     return dbg ? Cmd::toggle : Cmd::edit;
        case K::Tab:
        case K::TabReverse: return dbg ? Cmd::back : Cmd::nextPage;
        case K::Escape:     return dbg ? Cmd::back : Cmd::none;
        case K::Backspace:
        case K::Delete:     return dbg ? Cmd::free : Cmd::none;
        default:            break;
        }
        switch(cp) {
        case 'g': return Cmd::get;
        case 'q': return Cmd::quit;
        case 'c': return Cmd::clear;
        default:  break;
        }
        if(dbg) {
            switch(cp) {
            case ' ': return Cmd::toggle;
            case 'a': return Cmd::releaseAll;
            default:  return Cmd::none;
            }
        }
        switch(cp) {
        case '[': return Cmd::stepDown10;
        case ']': return Cmd::stepUp10;
        case 'd': return Cmd::toDefault;
        case 'R': return Cmd::defaults;
        case 'F': return Cmd::factory;
        case 's': return Cmd::store;
        case '1': return Cmd::window1;
        case '2': return Cmd::window2;
        case '3': return Cmd::window3;
        case '4': return Cmd::window4;
        case '5': return Cmd::graph1;
        case '6': return Cmd::graph2;
        case '7': return Cmd::graph3;
        case '8': return Cmd::graph4;
        case 'v': return Cmd::armsView;
        default:  return Cmd::none;
        }
    }

    /// A key's or a click's command, at once (input is not paced). `fromTab`: a click on the Station tab while on it.
    void act(Cmd  cmd,
             bool fromTab = false) {
        static_cast<void>(fromTab);
        auto const now = Tui::Clock::now();
        ++inputs_;
        // a two-step action waits for its own second press; anything else disarms it
        if(cmd != Cmd::defaults && cmd != Cmd::factory) { armed_ = Armed::none; }
        armedSelection_.reset();
        if(cmd != Cmd::toggle) { model_.disarm(); }
        switch(cmd) {
        case Cmd::none: break;
        case Cmd::up:
            if(onStation) {
                model_.select(-1);
            } else {
                selectedOutput_
                  = (selectedOutput_ + Tui::outputNames.size() - 1) % Tui::outputNames.size();
            }
            break;
        case Cmd::down:
            if(onStation) {
                model_.select(1);
            } else {
                selectedOutput_ = (selectedOutput_ + 1) % Tui::outputNames.size();
            }
            break;
        case Cmd::stepDown:   stepBy(-1); break;
        case Cmd::stepUp:     stepBy(1); break;
        case Cmd::stepDown10: stepBy(-10); break;
        case Cmd::stepUp10:   stepBy(10); break;
        case Cmd::edit:       openDialog(); break;
        case Cmd::toDefault:
            if(auto const c = model_.toDefault()) { send(*c); }
            break;
        case Cmd::defaults:
            if(armed_ == Armed::defaults) {
                armed_ = Armed::none;
                send(model_.defaults());
            } else {
                armed_ = Armed::defaults;
            }
            break;
        case Cmd::factory:
            if(armed_ == Armed::factory) {
                armed_ = Armed::none;
                for(auto const& c : model_.defaultsToFlash()) { send(c); }
            } else {
                armed_ = Armed::factory;
            }
            break;
        case Cmd::store:   send(model_.store()); break;
        case Cmd::clear:   send(Protocol::ClearCounters{model_.nextSeq("clear counters")}); break;
        case Cmd::get:     send(Protocol::Get{model_.nextSeq("get")}); break;
        case Cmd::window1:
        case Cmd::window2:
        case Cmd::window3:
        case Cmd::window4:
            window_     = static_cast<std::size_t>(cmd) - static_cast<std::size_t>(Cmd::window1);
            chartDirty_ = true;
            break;
        case Cmd::graph1:
        case Cmd::graph2:
        case Cmd::graph3:
        case Cmd::graph4:
            {
                auto const i
                  = static_cast<std::size_t>(cmd) - static_cast<std::size_t>(Cmd::graph1);
                shown_[i]   = !shown_[i];
                chartDirty_ = true;
                break;
            }
        case Cmd::armsView:
            splitArms_  = !splitArms_;
            chartDirty_ = true;
            break;
        case Cmd::nextPage:
            onStation ? setPage(Page::debug, now) : setPage(Page::station, now);
            break;
        case Cmd::back: setPage(Page::station, now); break;
        case Cmd::quit:
            sendHand(model_.handRelease(now, "quit"));
            if(screen_ != nullptr) { screen_->Exit(); }
            break;
        case Cmd::toggle:     sendHand(model_.handToggle(selectedOutput_, now)); break;
        case Cmd::free:       sendHand(model_.handFree(selectedOutput_, now)); break;
        case Cmd::releaseAll: sendHand(model_.handRelease(now, "Release all")); break;
        }
        refresh(dirtyAll, now);
        pacer_.drewFor(now);
    }

    void setPage(Page           page,
                 Tui::TimePoint now) {
        bool const station = page == Page::station;
        if(station == onStation) { return; }
        // leaving the debug page releases everything
        if(station) { sendHand(model_.handRelease(now, "left the debug page")); }
        onStation = station;
    }

    /// A selection's row: the first click arms, the second sends it - a tool there starts to heat.
    void pickSelection(std::uint8_t selection) {
        auto const& t = model_.tools();
        if(!t || selection == Protocol::connector(t->selected)) {
            act(Cmd::none);
            return;
        }
        bool const second = armedSelection_ == selection;
        act(Cmd::none);   // disarms
        if(second) {
            if(auto const c = model_.selectChannel(selection)) { send(*c); }
        } else {
            armedSelection_ = selection;
        }
        refresh(dirtyAll, Tui::Clock::now());
    }

    void pickTunable(std::size_t i) {
        if(i >= Remote::count) { return; }
        if(i == model_.selected()) {
            act(Cmd::edit);
            return;
        }
        model_.selectIndex(i);
        act(Cmd::none);
    }

    void pickOutput(std::size_t i) {
        if(i >= Tui::outputNames.size()) { return; }
        selectedOutput_ = i;
        act(Cmd::none);
    }

    void stepBy(int steps) {
        if(auto const c = model_.step(steps)) { send(*c); }
    }

    void send(Protocol::Command const& c) {
        if(!link_ || !link_->send(c)) { model_.nextSeq("not sent: no link"); }
    }

    void sendHand(std::optional<Protocol::ForceOutputs> const& c) {
        if(!c) { return; }
        if(!link_ || !link_->send(Protocol::Command{*c})) { model_.handNotSent(); }
    }

    // -- the value dialog -----------------------------------------------------------------------------------------

    void openDialog() {
        auto const  i    = model_.selected();
        auto const  info = Remote::view(i);
        auto const& v    = model_.tunables();
        auto const  fmt  = [&](std::int32_t raw) { return Tui::formatFixed(raw, info.decimals); };
        dialog->title    = std::format("Set {} ({})", info.name, info.unit);
        dialog->about    = std::format("{} - range {} .. {}, default {}",
                                       info.help,
                                       fmt(info.min),
                                       fmt(info.max),
                                       fmt(info.fallback));
        dialog->query    = v ? fmt(Remote::rawAt(*v, i)) : fmt(info.fallback);
        dialog->error.clear();
        choices_.clear();
        dialog->rows.clear();
        auto const choice = [&](std::int32_t raw, std::string what) {
            choices_.push_back(fmt(raw));
            dialog->rows.push_back(
              Tui::View::DialogRow{fmt(raw) + " " + std::string{info.unit}, std::move(what)});
        };
        choice(info.fallback, "the default");
        if(auto const& s = model_.stored()) {
            choice(Remote::rawAt(*s, i), "stored in the station's flash");
        }
        choice(info.min, "the least");
        choice(info.max, "the most");
        dialog->hint    = "a click on a choice takes it";
        dialog->buttons = {
          Tui::View::Chip{  "", "Cancel ",   "Esc"},
          Tui::View::Chip{"go",  "✓ Set ", "Enter"}
        };
        dialog->open = true;
    }

    void acceptDialog() {
        if(auto const c = model_.typed(dialog->query)) {
            send(*c);
            dialog->open = false;
        } else {
            dialog->error = model_.entryError();
        }
        refresh(dirtyAll, Tui::Clock::now());
    }

    bool dialogEvent(rtxui::Event const& event) {
        using K = rtxui::Event::Keyboard;
        if(auto const k = event.get_if<K>()) {
            if(k->special() == K::Escape) {
                dialog->open = false;
                return true;
            }
            if(k->special() == K::Return) {
                acceptDialog();
                return true;
            }
            // the focus stays in the field (the screen would move it to the page behind)
            if(k->special() == K::Tab || k->special() == K::TabReverse) { return true; }
        }
        // typing into the field, a press on it; the choices, the buttons and the backdrop take their own clicks
        return Component<StationApp>::OnEvent(event);
    }

    // -- the cards ------------------------------------------------------------------------------------------------

    void refreshAll(Tui::TimePoint now) { refresh(dirtyAll, now); }

    void refresh(unsigned       dirty,
                 Tui::TimePoint now) {
        if(dirty == 0) { return; }
        bool const input = dirty == dirtyAll;
        if((dirty & (dirtyLink | dirtyStatus | dirtyTick)) != 0) { refreshTop(now); }
        if((dirty & (dirtyLink | dirtyStatus)) != 0 || input) { refreshTabs(); }
        if(input) { refreshKeys(); }
        showSuspects = !model_.suspects().lines.empty() || model_.backupFail().has_value();
        if(onStation) {
            if((dirty & (dirtyStatus | dirtyTelemetry | dirtyTunables)) != 0) { refreshIron(); }
            if((dirty & (dirtyTools | dirtyTunables)) != 0 || input) { refreshTools(); }
            if((dirty & (dirtyTools | dirtyStatus | dirtyTelemetry)) != 0 || input) {
                refreshEvents();
            }
            if(chartDirty_) { refreshChart(); }
            if((dirty & (dirtyTunables | dirtyAck)) != 0 || input) { refreshTune(); }
            // the ADC rows move with every Telemetry and Status: the card shows them as of the last Diagnostics (1 Hz)
            if((dirty & dirtyDiagnostics) != 0 || input) { refreshDiag(); }
            if((dirty & (dirtyStatus | dirtyDiagnostics)) != 0 || input) {
                refreshSuspects(*suspectsStation);
            }
        } else {
            if((dirty & (dirtyStatus | dirtyAck | dirtyTick | dirtyLink)) != 0 || input) {
                refreshOutputs(now);
            }
            if((dirty & (dirtyStatus | dirtyTelemetry | dirtyDiagnostics)) != 0 || input) {
                refreshCurrent();
            }
            if((dirty & (dirtyStatus | dirtyDiagnostics)) != 0 || input) {
                refreshSuspects(*suspectsDebug);
            }
        }
    }

    void refreshTop(Tui::TimePoint now) {
        auto&      b    = *top;
        auto const link = model_.link(now);
        b.linkText      = std::string{Tui::name(link)}
                        + (model_.path().empty() ? "" : "  " + barPath(model_.path()));
        if(link == Tui::LinkState::missing) { b.linkText += "  (is `just log` running?)"; }
        b.linkCls     = link == Tui::LinkState::live    ? "good"
                      : link == Tui::LinkState::waiting ? "warn"
                                                        : "bad";
        auto const& s = model_.status();
        if(!s) {
            b.stateText = "-";
            b.stateCls.clear();
            return;
        }
        b.stateText      = std::string{Tui::name(s->state)};
        b.stateCls       = s->state == Protocol::State::solder   ? "solder"
                         : s->state == Protocol::State::sleep    ? "sleep"
                         : s->state == Protocol::State::standby  ? "standby"
                         : s->state == Protocol::State::remove   ? "remove"
                         : s->state == Protocol::State::shutdown ? "shutdown"
                                                                 : "";
        auto const light = Front::light(s->front.led);
        b.led            = css(light.r, light.g, light.b);
        b.digits         = Tui::digits(s->front);
        b.ledText        = std::string{Tui::name(s->front.led)};
        b.uptime         = clock(
          std::chrono::duration_cast<std::chrono::duration<std::uint64_t>>(s->uptime).count());
        if(model_.latched()) {
            b.latchText = "LATCHED - power-cycle";
            b.latchCls  = "bad";
            b.latchUsed = 3600;
        } else {
            b.latchText = clock(s->latchIn.count());
            b.latchCls  = s->latchIn < std::chrono::minutes{10} ? "warn" : "muted";
            b.latchUsed
              = 3600 - static_cast<int>(std::min<std::uint32_t>(s->latchIn.count(), 3600));
        }
        b.resetText.clear();
        if(model_.resets() != 0 && model_.lastReset()) {
            auto const ago
              = std::chrono::duration_cast<std::chrono::seconds>(now - *model_.lastReset()).count();
            if(ago < 30) { b.resetText = "  station reset " + std::to_string(ago) + " s ago"; }
        }
    }

    void refreshTabs() {
        tabs->tabs = {
          Tui::View::Chip{           onStation ? "on" : "",                "Station", ""},
          Tui::View::Chip{onStation ? "debug" : "debug on", "DEBUG: outputs by hand", ""}
        };
        auto const& s = model_.status();
        tabs->forced  = s && s->forced != 0 ? " FORCED: " + Tui::outputList(s->forced) + " " : "";
    }

    void refreshKeys() {
        keys->keys.clear();
        auto const add = [&](auto const& list) {
            for(auto const& k : list) { keys->keys.push_back(Tui::View::Chip{"", k.text, k.key}); }
        };
        if(onStation) {
            add(stationKeys);
        } else {
            add(debugKeys);
        }
    }

    void refreshIron() {
        auto&       c = *iron;
        auto const& t = model_.telemetry();
        auto const& s = model_.status();
        if(t) {
            c.tipBig        = Tui::bigText(Tui::deciC(t->tip));
            auto const near = Tui::degreesDiff(5);
            auto const cls  = [&](Protocol::DeciDegC tip) {
                auto const diff = tip - t->setpoint;
                return t->setpoint > Protocol::DeciDegC{} && diff > -near && diff < near ? "on-set"
                     : tip >= Tui::degreesDiff(150)                                      ? "hot"
                     : tip >= Tui::degreesDiff(50)                                       ? "warm"
                                                                                         : "cold";
            };
            auto const load = [&](std::size_t arm) {
                return "≈ " + Tui::graphText(model_.history(), Tui::Graph::power, arm) + "  "
                     + Tui::graphText(model_.history(), Tui::Graph::current, arm);
            };
            c.tipCls = cls(t->tip);
            c.load   = load(0);
            c.hasB   = t->armB.has_value();
            c.bigCls = c.hasB ? "two" : "";
            if(t->armB) {
                c.spread  = "arm A";
                c.tipBBig = Tui::bigText(Tui::deciC(t->armB->tip));
                c.tipBCls = cls(t->armB->tip);
                c.loadB   = load(1);
            } else {
                c.spread = Tui::shown(t->tipMin) + " .. " + Tui::shown(t->tipMax);
            }
            c.setText = Tui::shown(t->setpoint);
            c.pidText = Tui::formatPid(t->pid) + " / 10";
            c.dutyPermille
              = t->halfCycles == 0 ? 0 : static_cast<int>(1000U * t->heatedCycles / t->halfCycles);
            c.dutyText = std::to_string(t->heatedCycles) + "/" + std::to_string(t->halfCycles)
                       + " half-cycles";
        } else if(c.tipBig.empty()) {
            c.tipBig = Tui::bigText("---.-");
        }
        if(!s) { return; }
        c.knobText       = Tui::shown(s->preset);
        bool const dirty = (s->flags & Protocol::Flag::presetDirty) != 0;
        if(dirty) { c.knobText += "  (press to take)"; }
        c.knobCls                           = dirty ? "blink" : "";
        std::tie(c.heaterText, c.heaterCls) = heater(*s, t);
        if(s->tipFault == 0 && model_.gainsAreZero()) {
            c.heaterText = "off: kp and ki are 0";
            c.heaterCls  = "warn";
        }
        if((s->flags & Protocol::Flag::tipRemoved) != 0) {
            c.posText = "removed from the handle";
            c.posCls  = "warn";
        } else if((s->flags & Protocol::Flag::tipInSleep) != 0) {
            c.posText = "in the holder";
            c.posCls  = "good";
        } else {
            c.posText = "in hand";
            c.posCls  = "";
        }
    }

    /// The heater as a person reads it: a fault or a hold from the Status, else the last Telemetry's heated
    /// half-cycles - not the Status's heater flag, which flips with each half-cycle while the delivery interleaves the
    /// heat (a Status each time: up to 100 a second, and a frame each).
    [[nodiscard]] static std::pair<std::string,
                                   std::string>
    heater(Protocol::Status const&                   s,
           std::optional<Protocol::Telemetry> const& t) {
        if((s.flags & Protocol::Flag::tipNotHeating) != 0) {
            return {std::string{"off: "} + std::string{Tui::tipFaultText(s.tipFault)}, "bad"};
        }
        if((s.flags & Protocol::Flag::tipHeld) != 0) {
            return {std::string{"held: "} + std::string{Tui::tipFaultText(s.tipFault)}, "warn"};
        }
        if((s.flags & Protocol::Flag::transformerHot) != 0) {
            return {"held: transformer hot", "warn"};
        }
        if(!t) { return {(s.flags & Protocol::Flag::heaterOn) != 0 ? "ON" : "off", "muted"}; }
        if(t->heatedCycles == 0) { return {"off", "muted"}; }
        return {std::format("ON in {} of {} half-cycles", t->heatedCycles, t->halfCycles), "hot"};
    }

    /// A chart's rows as one flat run list (RTXUI's loop items carry strings only), "\n" ending a row.
    static void flatten(Tui::Chart const&            plot,
                        std::vector<Tui::View::Run>& out) {
        for(std::size_t r = 0; r < plot.rows.size(); ++r) {
            out.push_back(Tui::View::Run{"axis", plot.rows[r].axis});
            for(auto const& run : plot.rows[r].runs) {
                out.push_back(Tui::View::Run{run.style, run.text});
            }
            out.back().text += "\n";
        }
    }

    void refreshTools() {
        auto&       c = *tools;
        auto const& t = model_.tools();
        c.rows.clear();
        c.hintCls = "dim";
        if(!t) {
            c.hint = "the station did not say yet";
            return;
        }
        for(auto const& r : Tui::toolRows(*t)) {
            c.rows.push_back(Tui::View::ToolLine{.cls     = r.selected ? "marked" : "",
                                                 .where   = (r.selected ? "▶ " : "  ") + r.where,
                                                 .what    = r.what,
                                                 .whatCls = r.cls,
                                                 .detail  = r.detail});
        }
        if(armedSelection_) {
            c.hint    = Tui::selectionWarning(*armedSelection_);
            c.hintCls = "warn";
        } else if(Tui::undecided(*t)) {
            c.hint    = "two tools: pull one, or click the row to heat";
            c.hintCls = "warn";
        } else {
            c.hint = "the station follows the tool; one at a time";
        }
    }

    void refreshEvents() {
        auto& rows = events->rows;
        rows.clear();
        // the right column: the bars and the key line (3), the tunables, the diagnostics and this card's border (2)
        constexpr std::size_t others = 3 + 10 + Remote::count + 21 + 2;
        auto const n = std::clamp<std::size_t>(rows_ > others ? rows_ - others : 0, 3, 30);
        for(auto const& e : model_.events()) {
            if(rows.size() == n) { break; }
            rows.push_back(Tui::View::KeyValue{
              clock(static_cast<std::uint64_t>(
                std::chrono::duration_cast<std::chrono::seconds>(e.at).count())),
              e.text,
              e.cls});
        }
        if(rows.empty()) { rows.push_back(Tui::View::KeyValue{"", "nothing yet", "dim"}); }
    }

    void refreshChart() {
        chartDirty_ = false;
        auto& c     = *chart;
        c.windows.clear();
        for(std::size_t i = 0; i < windows.size(); ++i) {
            c.windows.push_back(Tui::View::Chip{i == window_ ? "toggle on" : "toggle",
                                                windows[i].second,
                                                " " + std::to_string(i + 1)});
        }
        bool const two = model_.twoArms();
        c.shown.clear();
        for(std::size_t i = 0; i < Tui::graphs.size(); ++i) {
            c.shown.push_back(Tui::View::Chip{shown_[i] ? "toggle on" : "toggle",
                                              std::string{Tui::name(Tui::graphs[i])},
                                              " " + std::to_string(i + 5)});
        }
        if(two) {
            c.shown.push_back(
              Tui::View::Chip{splitArms_ ? "toggle on" : "toggle", "A and B apart", " v"});
        }
        // the graph card's inside: the terminal less the right column (60), the body's padding (2), the gap (1),
        // the card's border and padding (4); the height what the bar and the tabs (2), the iron card (9: borders,
        // six rows, its duty bar), the tools card (7), this card's border and its two button rows (4) and the key
        // line (1) leave
        constexpr std::size_t fixed   = 2 + 9 + 7 + 4 + 1;
        auto const            samples = windows[window_].first;
        auto const&           h       = model_.history();
        auto const            width = std::max<std::size_t>(30, columns_ > 67 ? columns_ - 67 : 30);
        auto const            height = std::max<std::size_t>(6, rows_ > fixed ? rows_ - fixed : 0);
        auto const            wanted = static_cast<std::size_t>(std::ranges::count(shown_, true));
        auto const            plan   = Tui::layout(height, two && splitArms_ ? 2 : 1, wanted);

        auto&      out  = c.runs;
        auto const head = [&](std::string cls, std::string text) {
            out.push_back(Tui::View::Run{std::move(cls), std::move(text)});
        };
        auto const temperature = [&](Tui::Arms arms) {
            head("label", "TEMPERATURE °C  ");
            if(arms != Tui::Arms::onlyB) { head("tip", two ? "━ arm A  " : "━ tip  "); }
            if(two && arms != Tui::Arms::onlyA) { head("arm-b", "━ arm B  "); }
            head("set", "━ setpoint\n");
            flatten(Tui::temperatureChart(h, samples, width, plan.temperatureRows, arms), out);
        };
        out.clear();
        if(two && splitArms_) {
            temperature(Tui::Arms::onlyA);
            temperature(Tui::Arms::onlyB);
        } else {
            temperature(Tui::Arms::all);
        }
        std::size_t left = plan.others;
        for(std::size_t i = 0; i < Tui::graphs.size() && left != 0; ++i) {
            if(!shown_[i]) { continue; }
            --left;
            auto const g = Tui::graphs[i];
            head("label", std::string{graphHeads[i].first});
            head("tip", (two ? "━ A " : "━ ") + Tui::graphText(h, g, 0) + "  ");
            if(two) { head("arm-b", "━ B " + Tui::graphText(h, g, 1) + "  "); }
            head("dim", std::string{graphHeads[i].second} + "\n");
            flatten(Tui::graphChart(h, samples, width, Tui::otherRows, g), out);
        }
        if(plan.others < wanted) {
            head("dim",
                 std::format("{} more: the window is too low for them", wanted - plan.others));
        }
    }

    /// Tui::graphs' heads: the name with its unit, and what the value is.
    static constexpr std::array<std::pair<std::string_view, std::string_view>, Tui::graphs.size()>
      graphHeads{
        {{"POWER ≈ W  ", "mean over 1 s, at 24 / 48 V nominal"},
         {"CURRENT A  ", "peak of the heated half-cycles"},
         {"DUTY %  ", "heated half-cycles of all"},
         {"PID OUT  ", "0..10, what the loop asks for"}}
    };

    void refreshTune() {
        auto&       c = *tune;
        auto const& v = model_.tunables();
        c.rows.clear();
        for(std::size_t i = 0; i < Remote::count; ++i) {
            auto const info  = Remote::view(i);
            auto const def   = Tui::formatFixed(info.fallback, info.decimals);
            auto const value = v ? Tui::formatTunable(i, Remote::rawAt(*v, i)) : std::string{"-"};
            c.rows.push_back(Tui::View::TuneRow{
              .cls   = i == model_.selected() ? "marked"
                     : v                      ? ""
                                              : "dimmed",
              .name  = std::string{i == model_.selected() ? "▶ " : "  "} + std::string{info.name},
              .value = value + (model_.unsaved(i) ? " ●" : ""),
              .range = Tui::formatFixed(info.min, info.decimals) + "-"
                     + Tui::formatFixed(info.max, info.decimals) + " (" + def + ")"});
        }
        c.edit = {
          Tui::View::Chip{  "",      "-1 ",     "←"},
          Tui::View::Chip{  "",      "+1 ",     "→"},
          Tui::View::Chip{  "",     "-10 ",     "["},
          Tui::View::Chip{  "",     "+10 ",     "]"},
          Tui::View::Chip{"go",    "Set… ", "Enter"},
          Tui::View::Chip{  "", "Default ",     "d"}
        };
        c.store = {
          Tui::View::Chip{                                           "","Store ","s"                      },
          Tui::View::Chip{     armed_ == Armed::defaults ? "armed" : "",
                          armed_ == Armed::defaults ? "Again: defaults! " : "Defaults ",
                          "R R"},
          Tui::View::Chip{armed_ == Armed::factory ? "armed" : "danger",
                          armed_ == Armed::factory ? "Again: → flash! " : "Defaults → flash ",
                          "F F"}
        };
        c.help = std::string{Remote::view(model_.selected()).help};
        if(model_.unsaved(model_.selected())) {
            c.help += " - stored: "
                    + Tui::formatTunable(model_.selected(),
                                         Remote::rawAt(*model_.stored(), model_.selected()));
        }
        auto const unsaved = model_.unsavedCount();
        c.storeText        = !model_.stored() ? ""
                           : unsaved == 0 ? "✓ all stored"
                                          : "● " + std::to_string(unsaved) + " not stored - s stores";
        c.storeCls         = unsaved == 0 ? "good" : "warn";
        c.answer           = model_.answer();
        c.answerCls        = model_.answerBad() ? "bad" : "muted";
        if(armed_ == Armed::defaults) {
            c.answer
              = "R (or the button) again: every tunable but the solder temp to its default, in RAM";
            c.answerCls = "warn";
        } else if(armed_ == Armed::factory) {
            c.answer
              = "F (or the button) again: the defaults into the flash - the stored set is gone";
            c.answerCls = "warn";
        }
    }

    void refreshDiag() {
        auto& rows = diag->rows;
        rows.clear();
        auto const& d   = model_.diagnostics();
        auto const& t   = model_.telemetry();
        auto const& s   = model_.status();
        auto const  add = [&](std::string k, std::string v, std::string cls = "") {
            rows.push_back(Tui::View::KeyValue{std::move(k), std::move(v), std::move(cls)});
        };
        if(!d) {
            add("-", "no diagnostics yet");
            return;
        }
        auto const half
          = std::chrono::duration<double>(d->mainsHalfPeriod[0] + d->mainsHalfPeriod[1]) / 2;
        mp_units::quantity<Protocol::si::hertz, double> hz{};
        if(half.count() > 0) {
            hz = (1.0 / (2.0 * half.count() * Protocol::si::second)).in(Protocol::si::hertz);
        }
        add("mains",
            std::format("{::N[.2f]}  ({} / {})",
                        hz,
                        Tui::shown(d->mainsHalfPeriod[0]),
                        Tui::shown(d->mainsHalfPeriod[1])),
            half < std::chrono::milliseconds{8} || half > std::chrono::milliseconds{11} ? "warn"
                                                                                        : "");
        if(!d->transformer) {
            add("transformer", "no reading", "warn");
        } else {
            add("transformer",
                Tui::shown(*d->transformer),
                *d->transformer >= Tui::degreesDiff(50) ? "bad" : "");
        }
        add("off current +",
            Tui::offCurrentText(d->offCurrent[0]),
            Tui::offCurrentHigh(d->offCurrent[0]) ? "bad" : "");
        add("off current -",
            Tui::offCurrentText(d->offCurrent[1]),
            Tui::offCurrentHigh(d->offCurrent[1]) ? "bad" : "");
        if(t) {
            add("ADC tip/current",
                std::to_string(t->rawTemp) + " / " + std::to_string(t->rawCurrent));
        }
        if(s) { add("ADC cycle", std::string{Tui::name(s->adc)}); }
        if(auto const& c = model_.calibration()) {
            add("tip calibration",
                Tui::shown(c->value.perCount) + " a count, offset " + Tui::shown(c->value.offset)
                  + (c->calibrated ? "" : "  (default)") + (c->pending ? "  store pending" : ""),
                c->pending ? "warn" : "");
        }
        add("ADC conversions", std::to_string(d->adcConversions));
        add("reset cause",
            std::string{Tui::name(d->resetCause)},
            d->resetCause == Protocol::ResetCause::wdt
                || d->resetCause == Protocol::ResetCause::bod33
              ? "warn"
              : "");
        add("fuse bits",
            d->fusesOk ? "ok" : "NOT WRITTEN (retried at boot)",
            d->fusesOk ? "good" : "bad");
        add("EEPROM temp",
            Tui::shown(d->eeprom) + (d->eepromPending ? "  store pending" : ""),
            d->eepromPending ? "warn" : "");
        add("longest turn",
            Tui::shown(d->maxTurn),
            d->maxTurn > std::chrono::milliseconds{500} ? "warn" : "");
        auto const counters = [](Protocol::LinkCounters const& c) {
            return std::to_string(c.framesIn) + " in  " + std::to_string(c.framesOut) + " out  "
                 + std::to_string(c.badBytes) + " bad  " + std::to_string(c.dropped) + " dropped";
        };
        add("probe link", counters(d->probe), d->probe.badBytes != 0 ? "warn" : "");
        add("UART link", counters(d->uart), d->uart.badBytes != 0 ? "warn" : "");
        add("reports here",
            std::to_string(model_.reports()) + "  resets seen " + std::to_string(model_.resets()));
    }

    void refreshSuspects(Tui::View::SuspectsCard& c) {
        auto const s = model_.suspects();
        c.hasBanner  = !s.banner.empty();
        c.banner     = s.banner;
        c.lines.clear();
        for(std::size_t i = 0; i < s.lines.size(); ++i) {
            // a fault's headline, then what it can mean
            bool const head = i == 0 && model_.status() && model_.status()->tipFault != 0;
            c.lines.push_back(Tui::View::Run{head ? "head" : "", s.lines[i]});
        }
        if(c.lines.empty() && !c.hasBanner) {
            c.lines.push_back(Tui::View::Run{
              "muted",
              "nothing to suspect: no tip guard fault, the off current under "
                + Tui::signedCurrent(Tui::offCurrentLimit).substr(1) + " in both polarities"});
        }
        c.legendCls
          = c.hasBanner || (model_.status() && model_.status()->tipFault != 0) ? "debug" : "";
    }

    void refreshOutputs(Tui::TimePoint now) {
        auto& c = *outputs;
        c.rows.clear();
        for(std::size_t i = 0; i < Tui::outputNames.size(); ++i) {
            auto const r = model_.outputRow(i);
            c.rows.push_back(Tui::View::OutRow{
              .cls       = i == selectedOutput_ ? "marked" : "",
              .name      = std::string{i == selectedOutput_ ? "▶ " : "  "} + std::string{r.name},
              .pin       = std::string{r.pin},
              .button    = r.askedText,
              .buttonCls = r.armed                     ? "armed"
                         : r.asked == Tui::Asked::high ? "toggle hi"
                         : r.asked == Tui::Asked::low  ? "toggle lo"
                                                       : "toggle",
              .station   = r.stationText,
              .level     = r.levelText,
              .levelCls  = r.mismatch            ? "warn"
                         : r.levelText == "high" ? "good"
                                                 : "muted",
              .freeable  = r.asked != Tui::Asked::station,
              .part      = std::string{r.part}});
        }
        c.answer = model_.handAnswer().empty() ? "nothing forced by this tui" : model_.handAnswer();
        c.answerCls      = model_.handAnswerBad() ? "bad" : "muted";
        auto const& hand = model_.hand();
        if(hand.forcing() && hand.sentAt()) {
            auto const ago = std::chrono::duration<double>(now - *hand.sentAt()).count();
            c.keepalive
              = std::format("forcing {} - kept {} times, last sent {:.1f} s ago (hold 2 s)",
                            hand.describe(),
                            model_.kept(),
                            ago);
        } else {
            c.keepalive = "keepalive idle: nothing forced by this tui";
        }
        c.hasHeat = hand.heats();
        c.heat
          = c.hasHeat
            ? "The heater circuit is closed by this tui (tipComSw ON, a tip selected): the tip "
              "heats at full power - in open air it glows in about 20 s. Release all (a) ends it."
            : "";
    }

    void refreshCurrent() {
        auto& rows = current->rows;
        rows.clear();
        auto const add = [&](std::string k, std::string v, std::string cls = "") {
            rows.push_back(Tui::View::KeyValue{std::move(k), std::move(v), std::move(cls)});
        };
        auto const& d = model_.diagnostics();
        auto const& t = model_.telemetry();
        auto const& s = model_.status();
        if(d) {
            add("off current +",
                Tui::offCurrentText(d->offCurrent[0]),
                Tui::offCurrentHigh(d->offCurrent[0]) ? "bad" : "");
            add("off current -",
                Tui::offCurrentText(d->offCurrent[1]),
                Tui::offCurrentHigh(d->offCurrent[1]) ? "bad" : "");
            add("", "unheated half-cycles, last second", "dim");
        } else {
            add("off current", "no diagnostics yet", "dim");
        }
        if(t) {
            add("last sample",
                std::format("raw {} ≈ {} (nominal zero)",
                            t->rawCurrent,
                            Tui::signedCurrent(Tui::nominalCurrent(t->rawCurrent))));
            add("tip",
                Tui::shown(t->tip) + (t->armB ? " / " + Tui::shown(t->armB->tip) : std::string{})
                  + "  set " + Tui::shown(t->setpoint) + "  PID " + Tui::formatPid(t->pid));
        }
        if(s) {
            auto const [text, cls] = heater(*s, t);
            add("heater", text, cls);
            add("state",
                std::string{Tui::name(s->state)}
                  + (model_.latched() ? "  latched: refuses every force" : ""),
                model_.latched() ? "bad" : "");
            add("forced", Tui::outputList(s->forced), s->forced != 0 ? "warn" : "");
            add("pins high", Tui::outputList(s->outputs));
        }
    }

    // -- state ----------------------------------------------------------------------------------------------------

    Tui::Model                           model_;
    std::unique_ptr<Host::Link>          link_;
    rtxui::Screen*                       screen_{};
    Tui::Pacer                           pacer_;
    std::mutex                           inboxMutex_;
    std::vector<Incoming>                inbox_;
    bool                                 tapping_{};
    std::vector<std::string>             tapped_;
    unsigned                             dirty_{dirtyAll};
    bool                                 chartDirty_{true};
    Armed                                armed_{Armed::none};
    std::size_t                          window_{1};
    std::array<bool, Tui::graphs.size()> shown_{true, true, false, false};
    bool                                 splitArms_{true};   // tweezers: a temperature graph an arm
    std::optional<std::uint8_t> armedSelection_;   // the tools row whose next click selects it
    std::size_t                 selectedOutput_{};
    std::size_t                 columns_{140};
    std::size_t                 rows_{40};
    std::vector<std::string>    choices_;   // the dialog's choices, as the field takes them
    // JBC_TUI_STATS
    Tui::TimePoint started_{};
    double         startedCpu_{};
    std::size_t    reports_{};
    std::size_t    wakes_{};
    std::size_t    frames_{};
    double         frameSeconds_{};
    std::size_t    inputs_{};
};

/// `--dump [path] [baud=N] [until=REGEX ...] [defaults] [set=INDEX:VALUE ...] [store] [force=...] [release]
/// [cal=...] [for=SECONDS]`
int dump(int    argc,
         char** argv) {
    std::string                                        path;
    unsigned                                           baud = 115'200;
    std::vector<std::regex>                            untils;
    std::vector<std::pair<std::uint8_t, std::int32_t>> sets;
    std::optional<std::chrono::seconds>                limit;
    std::vector<Protocol::ForceOutputs>                forces;
    std::optional<Protocol::SetCalibration>            calibration;
    bool                                               store    = false;
    bool                                               defaults = false;
    for(int i = 2; i < argc; ++i) {
        std::string_view const arg{argv[i]};
        if(arg == "store") {
            store = true;
        } else if(arg == "defaults") {
            defaults = true;
        } else if(arg.starts_with("until=")) {
            untils.emplace_back(std::string{arg.substr(6)});
        } else if(arg.starts_with("set=")) {
            auto const colon = arg.find(':');
            if(colon == std::string_view::npos) {
                std::fprintf(stderr, "set=INDEX:VALUE, not '%s'\n", argv[i]);
                return 2;
            }
            auto const index = std::atoi(std::string{arg.substr(4, colon - 4)}.c_str());
            if(index < 0 || index >= Remote::count) {
                std::fprintf(stderr,
                             "set=INDEX:VALUE: INDEX 0..%d, not '%s'\n",
                             Remote::count - 1,
                             argv[i]);
                return 2;
            }
            sets.emplace_back(
              static_cast<std::uint8_t>(index),
              static_cast<std::int32_t>(std::atol(std::string{arg.substr(colon + 1)}.c_str())));
        } else if(arg.starts_with("force=") || arg == "release") {
            auto const f = Tui::parseForce(arg == "release" ? arg : arg.substr(6),
                                           static_cast<std::uint16_t>(200 + forces.size()));
            if(!f) {
                std::fprintf(stderr,
                             "force=NAME:0|1[,NAME:0|1 ...][@MS] or release, not '%s'\n",
                             argv[i]);
                return 2;
            }
            forces.push_back(*f);
        } else if(arg.starts_with("cal=")) {
            std::string why;
            calibration = Tui::parseCalibration(arg.substr(4), 300, why);
            if(!calibration) {
                std::fprintf(stderr, "cal=: %s, not '%s'\n", why.c_str(), argv[i]);
                return 2;
            }
        } else if(arg.starts_with("for=")) {
            limit = std::chrono::seconds{std::atoi(std::string{arg.substr(4)}.c_str())};
        } else if(arg.starts_with("baud=")) {
            baud = static_cast<unsigned>(std::atoi(std::string{arg.substr(5)}.c_str()));
        } else if(path.empty()) {
            path = arg;
        } else {
            std::fprintf(stderr, "unknown: %s\n", argv[i]);
            return 2;
        }
    }

    std::mutex                      mutex;
    std::condition_variable         changed;
    std::size_t                     matched      = 0;
    bool                            haveTunables = false;
    bool                            up           = false;
    std::optional<Protocol::Uptime> lastUptime;
    Host::Link                      link{path,
                                         rttLogDir(),
                                         baud,
                                         [&](Protocol::Report const& r) {
                        std::lock_guard const lock{mutex};
                        auto                  line = Tui::Model::dumpLine(r);
                        // the Model's reset rule: the uptime went back
                        if(auto const* s = std::get_if<Protocol::Status>(&r)) {
                            if(lastUptime && s->uptime < *lastUptime) {
                                line = "station reset\n" + line;
                            }
                            lastUptime = s->uptime;
                        }
                        std::printf("%s\n", line.c_str());
                        std::fflush(stdout);
                        if(std::holds_alternative<Protocol::Tunables>(r)) { haveTunables = true; }
                        if(matched < untils.size() && std::regex_search(line, untils[matched])) {
                            ++matched;
                        }
                        changed.notify_all();
                                         },
                                         [&](Host::LinkEvent e, std::string const& p) {
                        std::lock_guard const lock{mutex};
                        std::printf("link %s %s\n",
                                    e == Host::LinkEvent::up        ? "up"
                                    : e == Host::LinkEvent::missing ? "missing"
                                                                    : "refused",
                                    p.c_str());
                        std::fflush(stdout);
                        up = e == Host::LinkEvent::up;
                        changed.notify_all();
                                         }};

    std::unique_lock lock{mutex};
    auto const deadline = std::chrono::steady_clock::now() + limit.value_or(std::chrono::hours{24});
    // the link must come up (no limit: two seconds for it)
    if(!changed.wait_until(lock,
                           limit ? deadline : std::chrono::steady_clock::now() + 2s,
                           [&] { return up; }))
    {
        std::fprintf(stderr, "no link - is `just log` running, or the path right?\n");
        return 1;
    }
    if(!sets.empty() || store || defaults) {
        changed.wait_until(lock, deadline, [&] { return haveTunables; });
        std::uint16_t seq = 100;
        lock.unlock();
        if(defaults) { link.send(Protocol::ResetTunables{seq++}); }
        for(auto const& [index, value] : sets) {
            link.send(Protocol::SetTunable{.seq = seq++, .value = Remote::tunableAt(index, value)});
        }
        if(store) { link.send(Protocol::StoreTunables{seq}); }
        lock.lock();
    }
    if(!forces.empty()) {
        lock.unlock();
        for(auto const& f : forces) { link.send(f); }   // seq 200, 201, ...
        lock.lock();
    }
    if(calibration) {
        lock.unlock();
        link.send(*calibration);   // seq 300
        lock.lock();
    }
    if(untils.empty()) {
        changed.wait_until(lock, limit ? deadline : std::chrono::steady_clock::now() + 2s, [] {
            return false;
        });
        return 0;
    }
    return changed.wait_until(lock, deadline, [&] { return matched == untils.size(); }) ? 0 : 3;
}

/// `keys=` as typed on a command line: \r (Enter), \e (Escape), \t (Tab), \x7f (Backspace), \\ and \xHH stand for those
/// bytes; mouse reports too (`\e[<0;10;5M`).
std::string unescape(std::string_view text) {
    std::string bytes;
    for(std::size_t i = 0; i < text.size(); ++i) {
        if(text[i] != '\\' || i + 1 == text.size()) {
            bytes += text[i];
            continue;
        }
        switch(char const c = text[++i]) {
        case 'r': bytes += '\r'; break;
        case 'n': bytes += '\n'; break;
        case 't': bytes += '\t'; break;
        case 'e': bytes += '\x1b'; break;
        case 'x':
            if(i + 2 < text.size()) {
                bytes
                  += static_cast<char>(std::stoi(std::string{text.substr(i + 1, 2)}, nullptr, 16));
                i += 2;
            } else {
                bytes += "\\x";
            }
            break;
        default: bytes += c; break;
        }
    }
    return bytes;
}

/// Where `text` starts on the screen: column (in code points, one cell each) and row, 0-based. `TEXT@ROW`: the TEXT
/// on the first line that holds ROW, after it (an output's button: `station@tipComSw`).
std::optional<std::pair<int,
                        int>>
cellOf(std::string const& screen,
       std::string_view   text) {
    std::string_view rowText;
    if(auto const at = text.rfind('@'); at != std::string_view::npos && at + 1 < text.size()) {
        rowText = text.substr(at + 1);
        text    = text.substr(0, at);
    }
    int row = 0;
    for(std::size_t start = 0; start <= screen.size(); ++row) {
        auto const end  = std::min(screen.find('\n', start), screen.size());
        auto const line = std::string_view{screen}.substr(start, end - start);
        auto const from = rowText.empty() ? std::size_t{0} : line.find(rowText);
        if(from == std::string_view::npos) {
            start = end + 1;
            continue;
        }
        if(auto const at = line.find(text, from); at != std::string_view::npos) {
            int column = 0;
            for(std::size_t b = 0; b < at; ++b) {
                if((static_cast<unsigned char>(line[b]) & 0xC0U) != 0x80U) { ++column; }
            }
            return std::pair{column, row};
        }
        start = end + 1;
    }
    return std::nullopt;
}

/// Whether a line of the screen matches.
bool shows(std::string const& screen,
           std::regex const&  pattern) {
    for(std::size_t start = 0; start <= screen.size();) {
        auto const end = std::min(screen.find('\n', start), screen.size());
        if(std::regex_search(screen.begin() + static_cast<std::ptrdiff_t>(start),
                             screen.begin() + static_cast<std::ptrdiff_t>(end),
                             pattern))
        {
            return true;
        }
        start = end + 1;
    }
    return false;
}

/// `--render [path] [WxH] [until=REGEX | shows=REGEX | keys=TEXT | click=TEXT ...] [for=SECONDS]`: the real screen,
/// headless (an RTXUI HeadlessScreen over the App against the live link), after the steps in the order given - for
/// the end-to-end test and for a look without a terminal. First it waits until the station said everything (a Status,
/// its Tunables, a Diagnostics and a Telemetry). `until=` waits for a report line as --dump prints it (or `link ...`)
/// that came after the step before; `shows=` until a line of the screen matches; `keys=` types into it (unescape());
/// `click=` clicks where that text starts on the screen (`click=TEXT@ROW`: on the line that holds ROW). `for=` (10 s): how long all the waits may take. Exit 1
/// without a link, 2 for a bad argument, 3 when a wait ran out or a click= text is not on the screen (the screen is
/// printed all the same).
int render(int    argc,
           char** argv) {
    struct Step {
        enum class Kind : std::uint8_t { until, shows, keys, click };
        Kind                      kind;
        std::string               text;
        std::optional<std::regex> pattern;
    };

    std::string          path;
    int                  width  = 150;
    int                  height = 44;
    std::chrono::seconds limit{10};
    std::vector<Step>    steps;
    for(int i = 2; i < argc; ++i) {
        std::string_view const arg{argv[i]};
        try {
            if(arg.starts_with("until=")) {
                steps.push_back({Step::Kind::until,
                                 std::string{arg.substr(6)},
                                 std::regex{std::string{arg.substr(6)}}});
            } else if(arg.starts_with("shows=")) {
                steps.push_back({Step::Kind::shows,
                                 std::string{arg.substr(6)},
                                 std::regex{std::string{arg.substr(6)}}});
            } else if(arg.starts_with("keys=")) {
                steps.push_back({Step::Kind::keys, unescape(arg.substr(5)), std::nullopt});
            } else if(arg.starts_with("click=") && arg.size() > 6) {
                steps.push_back({Step::Kind::click, std::string{arg.substr(6)}, std::nullopt});
            } else if(arg.starts_with("for=")) {
                limit = std::chrono::seconds{std::atoi(std::string{arg.substr(4)}.c_str())};
            } else if(auto const x = arg.find('x');
                      x != std::string_view::npos && !arg.starts_with("/")
                      && arg.find_first_not_of("0123456789x") == std::string_view::npos)
            {
                width  = std::atoi(std::string{arg.substr(0, x)}.c_str());
                height = std::atoi(std::string{arg.substr(x + 1)}.c_str());
            } else {
                path = arg;
            }
        } catch(std::regex_error const& e) {
            std::fprintf(stderr, "%s: %s\n", argv[i], e.what());
            return 2;
        }
    }
    auto app = rtxui::Ref<StationApp>::New();
    app->setSize(static_cast<std::size_t>(width), static_cast<std::size_t>(height));
    app->tapLines();
    rtxui::HeadlessScreen screen{app, width, height};
    app->connect(path, 115'200, nullptr);
    auto const deadline = std::chrono::steady_clock::now() + limit;
    auto const frame    = [&] {
        app->pump();
        screen.Input("");
        return screen.Text();
    };
    auto const waitFor = [&](auto const& done) {
        while(!done()) {
            if(std::chrono::steady_clock::now() > deadline) { return false; }
            std::this_thread::sleep_for(20ms);
        }
        return true;
    };
    // the station said everything
    auto const& m    = app->model();
    bool const  told = waitFor([&] {
        frame();
        return m.status() && m.tunables() && m.diagnostics() && m.telemetry();
    });
    if(m.path().empty() || m.link(Tui::Clock::now()) == Tui::LinkState::missing
       || m.link(Tui::Clock::now()) == Tui::LinkState::refused)
    {
        std::printf("%s\n", frame().c_str());
        std::fprintf(stderr, "no link - is `just log` running, or the path right?\n");
        return 1;
    }
    bool        ok   = told;
    std::size_t from = app->lines().size();   // until= looks from here: after the step before
    for(auto const& step : steps) {
        if(!ok) { break; }
        switch(step.kind) {
        case Step::Kind::until:
            ok = waitFor([&] {
                frame();
                auto const all = app->lines();
                for(; from < all.size(); ++from) {
                    if(std::regex_search(all[from], *step.pattern)) {
                        ++from;
                        return true;
                    }
                }
                return false;
            });
            break;
        case Step::Kind::shows: ok = waitFor([&] { return shows(frame(), *step.pattern); }); break;
        case Step::Kind::keys:
            frame();
            from = app->lines().size();
            screen.Input(step.text);
            break;
        case Step::Kind::click:
            {
                auto const text = frame();
                auto const at   = cellOf(text, step.text);
                if(!at) {
                    std::printf("%s\n", text.c_str());
                    std::fprintf(stderr, "click=%s: not on the screen\n", step.text.c_str());
                    app->shutdown();
                    return 3;
                }
                from = app->lines().size();
                screen.Click(at->first, at->second);
                break;
            }
        }
        if(!ok) { std::fprintf(stderr, "%s: did not come in time\n", step.text.c_str()); }
    }
    std::printf("%s\n", frame().c_str());
    app->shutdown();
    return ok ? 0 : 3;
}

}   // namespace

int main(int    argc,
         char** argv) {
    if(argc > 1 && std::string_view{argv[1]} == "--dump") { return dump(argc, argv); }
    if(argc > 1 && std::string_view{argv[1]} == "--render") { return render(argc, argv); }

    std::string path;
    unsigned    baud = 115'200;
    for(int i = 1; i < argc; ++i) {
        std::string_view const arg{argv[i]};
        if(arg.starts_with("baud=")) {
            baud = static_cast<unsigned>(std::atoi(std::string{arg.substr(5)}.c_str()));
        } else {
            path = arg;
        }
    }
    if(!Host::baudConstant(baud)) {
        std::fprintf(stderr, "baud=%u: not a rate this host's termios knows\n", baud);
        return 2;
    }

    auto app = rtxui::Ref<StationApp>::New();
    // the terminal's size now: the graph is cut to it, and a resize event need not come at the start
    if(auto const cells = terminalCells()) { app->setSize(cells->first, cells->second); }
    rtxui::Screen screen(app);
    screen.SetInline(false);
    app->connect(path, baud, &screen);
    screen.Loop();
    // however the loop ended (q, Escape, Ctrl+C): nothing stays forced
    app->shutdown();
    return 0;
}
