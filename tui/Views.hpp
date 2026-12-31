#pragma once
// jbc_tui's components (RTXUI), one per thing that changes on its own: RTXUI renders a component's whole template
// again when one of its bound values changed, so a Status (up to 100 a second from the station) re-renders the bar
// and the iron card, not the tunables or the chart. Their colours and looks: Theme.hpp (the uc_log window's). The App
// (main.cpp) fills them once per paced frame and takes what a click on them runs through their callbacks.
//
//   TopBar        the link, the state, the LED, the uptime and the 1 h latch
//   TabBar        the pages (a click picks one), what is forced, Refresh and Quit
//   IronCard      the tip: big digits (tweezers: both arms'), power, current, setpoint, knob, heater, PID, duty
//   ToolsCard     what is plugged in where; two clicks on a row heat that connector
//   ChartCard     the temperature and whichever graphs are chosen below it, the window's choice
//   TuneCard      the tunables (a click marks one, a click on the marked one edits it), their buttons
//   EventsCard    what happened: tools, faults, states, heat-up times
//   TextCard      a card of key/value rows (diagnostics, the heater current) with a tool in its first line
//   SuspectsCard  what a fault can mean (Suspects.hpp), a red banner when the heater cannot be switched off
//   OutputsCard   the debug page: one toggle per output, the station's readback, Release all
//   KeyLine       the keys of the page, each one a click
//   ValueDialog   a value edited over the window: its field, its choices, Cancel and Set (uc_log's Dialog)
#include "Theme.hpp"

#include <cstddef>
#include <functional>
#include <rtxui/rtxui.hpp>
#include <string>
#include <string_view>
#include <vector>

namespace Tui::View {

/// The index a click hands its handler (`Pick({$index})`): RTXUI passes it as text.
inline std::size_t argIndex(std::string const& arg) {
    std::size_t i = 0;
    for(char const c : arg) {
        if(c < '0' || c > '9') { return static_cast<std::size_t>(-1); }
        i = i * 10 + static_cast<std::size_t>(c - '0');
    }
    return arg.empty() ? static_cast<std::size_t>(-1) : i;
}

/// A styled piece of text: a chart's run, a suspect's line.
struct Run {
    std::string cls;
    std::string text;

    bool operator==(Run const&) const = default;
};

inline void Fields(Run const&        r,
                   rtxui::FieldSink& out) {
    out("cls", r.cls);
    out("text", r.text);
}

/// A clickable piece: a tab, a tool, a key hint, a dialog's button.
struct Chip {
    std::string cls;
    std::string text;
    std::string key;   // the key that does the same ("": none)

    bool operator==(Chip const&) const = default;
};

inline void Fields(Chip const&       c,
                   rtxui::FieldSink& out) {
    out("cls", c.cls);
    out("text", c.text);
    out("key", c.key);
}

struct KeyValue {
    std::string key;
    std::string value;
    std::string cls;

    bool operator==(KeyValue const&) const = default;
};

inline void Fields(KeyValue const&   kv,
                   rtxui::FieldSink& out) {
    out("key", kv.key);
    out("value", kv.value);
    out("cls", kv.cls);
}

struct TuneRow {
    std::string cls;   // "marked", "dimmed"
    std::string name;
    std::string value;
    std::string range;

    bool operator==(TuneRow const&) const = default;
};

inline void Fields(TuneRow const&    t,
                   rtxui::FieldSink& out) {
    out("cls", t.cls);
    out("name", t.name);
    out("value", t.value);
    out("range", t.range);
}

struct OutRow {
    std::string cls;   // "marked"
    std::string name;
    std::string pin;
    std::string button;       // what the tui forces: "station", "ON", "off", "click: 48 V!"
    std::string buttonCls;    // "toggle", "toggle hi", "toggle lo", "armed"
    std::string station;      // "forced" / "own"
    std::string level;        // "high" / "low"
    std::string levelCls;     // "warn": the pin does not read what the tui forces
    bool        freeable{};   // forced by the tui: a "free" button
    std::string part;

    bool operator==(OutRow const&) const = default;
};

inline void Fields(OutRow const&     r,
                   rtxui::FieldSink& out) {
    out("cls", r.cls);
    out("name", r.name);
    out("pin", r.pin);
    out("button", r.button);
    out("buttonCls", r.buttonCls);
    out("station", r.station);
    out("level", r.level);
    out("levelCls", r.levelCls);
    out("freeable", r.freeable);
    out("part", r.part);
}

/// A clickable list's handler: argIndex of the click's argument.
using Picked = std::function<void(std::size_t)>;

inline void call(Picked const&      f,
                 std::string const& arg) {
    if(f) { f(argIndex(arg)); }
}

// -- TopBar -----------------------------------------------------------------------------------------------------------

namespace Html {
    inline constexpr char topBar[] = R"html(
<div class="bar"><span class="brand"> JBC </span><span class="dim"> station remote  </span><span class="{linkCls}">● {linkText}</span><span class="fill"></span><span class="pill {stateCls}"> {stateText} </span><span> </span><span class="swatch" style="background-color: {led};">  </span><span class="digits"> {digits} </span><span> {ledText}</span><span class="dim">  up </span><span>{uptime}</span><span class="dim">  latch in </span><span class="{latchCls}">{latchText}</span><span> </span><progress value="{latchUsed}" max="3600" width="14" /><span class="warn">{resetText}</span></div>
<style>
  self { height: 1; flex-shrink: 0; white-space: pre; }
  .bar { display: flex; height: 1; width: 100%; min-width: 0; white-space: pre; overflow: hidden; padding: 0 1;
         background-color: var(--surface); user-select: none; }
  .brand { color: var(--ink); background-color: var(--hot); font-weight: bold; }
  .pill { font-weight: bold; color: var(--ink); background-color: var(--border); }
  .pill.solder { background-color: var(--hot); }
  .pill.sleep { background-color: var(--ok); }
  .pill.standby { background-color: var(--warn); }
  .pill.remove { background-color: var(--remove); }
  .pill.shutdown { background-color: var(--bad); color: var(--bright); }
  .swatch { width: 2; }
  .digits { font-weight: bold; color: var(--bad); background-color: var(--bg); }
)html";
}   // namespace Html

class TopBar : public rtxui::Component<TopBar> {
public:
    std::string linkText{"starting"};
    std::string linkCls{"bad"};
    std::string stateText{"-"};
    std::string stateCls;
    std::string led{"rgb(40, 40, 40)"};
    std::string digits{"   "};   // the station's display
    std::string ledText;         // what its LED says
    std::string uptime{"-"};
    std::string latchText{"-"};
    std::string latchCls{"muted"};
    int         latchUsed{};
    std::string resetText;

    TopBar() {
        Import("linkText", &TopBar::linkText);
        Import("linkCls", &TopBar::linkCls);
        Import("stateText", &TopBar::stateText);
        Import("stateCls", &TopBar::stateCls);
        Import("led", &TopBar::led);
        Import("digits", &TopBar::digits);
        Import("ledText", &TopBar::ledText);
        Import("uptime", &TopBar::uptime);
        Import("latchText", &TopBar::latchText);
        Import("latchCls", &TopBar::latchCls);
        Import("latchUsed", &TopBar::latchUsed);
        Import("resetText", &TopBar::resetText);
    }

    std::string_view view{Look::viewOf<Html::topBar, Look::cardLooks, Look::styleEnd>};
};

// -- TabBar -----------------------------------------------------------------------------------------------------------

namespace Html {
    inline constexpr char tabBar[] = R"html(
<div class="bar"><for each="{tabs}" as="t"><span class="tab {t.cls}" onclick="Pick({$index})">{t.text}</span></for><span class="dim"> Tab switches </span><span class="fill"></span><span class="forced">{forced}</span><for each="{tools}" as="b"><button class="{b.cls}" onclick="Press({$index})">{b.text}<span class="key">{b.key}</span></button></for></div>
<style>
  self { height: 1; flex-shrink: 0; white-space: pre; }
  .bar { display: flex; height: 1; width: 100%; min-width: 0; white-space: pre; overflow: hidden; padding-left: 1;
         color: var(--muted); user-select: none; }
  .tab { flex-shrink: 0; margin-right: 1; padding: 0 1; background-color: var(--raised); }
  .tab:hover { background-color: var(--hover-row); color: var(--bright); }
  .tab.on { background-color: var(--accent); color: var(--ink); font-weight: bold; }
  .tab.debug { color: var(--warn-text); }
  .tab.debug.on { background-color: var(--danger); color: var(--bright); }
  .fill { flex-grow: 1; }
  .dim { color: var(--dim); }
  .forced { flex-shrink: 1; min-width: 0; overflow: hidden; margin-right: 1; color: var(--bright);
            background-color: var(--danger); font-weight: bold; }
)html";
}   // namespace Html

class TabBar : public rtxui::Component<TabBar> {
public:
    std::vector<Chip> tabs;
    std::string       forced;   // what the station says is forced ("" none)
    std::vector<Chip> tools;
    Picked            picked;    // a click on tabs[i]
    Picked            pressed;   // a click on tools[i]

    TabBar() {
        Import("tabs", &TabBar::tabs);
        Import("forced", &TabBar::forced);
        Import("tools", &TabBar::tools);
        Import("Pick", [this](std::string const& arg) { call(picked, arg); });
        Import("Press", [this](std::string const& arg) { call(pressed, arg); });
    }

    std::string_view view{Look::viewOf<Html::tabBar, Look::buttonLooks, Look::styleEnd>};
};

// -- IronCard ---------------------------------------------------------------------------------------------------------

namespace Html {
    inline constexpr char ironCard[] = R"html(
<div class="card"><div class="frame">
  <div class="readout">
    <div class="big-col {bigCls}"><span class="big {tipCls}">{tipBig}</span><span class="load">{load}</span><span class="muted">{spread}</span></div>
    <if condition="{hasB}"><div class="big-col two"><span class="big {tipBCls}">{tipBBig}</span><span class="load">{loadB}</span><span class="arm-b">arm B</span></div></if>
    <div class="side">
      <div class="line"><span class="ik">setpoint</span><span class="v">{setText}</span></div>
      <div class="line"><span class="ik">knob</span><span class="v {knobCls}">{knobText}</span></div>
      <div class="line"><span class="ik">tip</span><span class="v {posCls}">{posText}</span></div>
      <div class="line"><span class="ik">heater</span><span class="v {heaterCls}">{heaterText}</span></div>
      <div class="line"><span class="ik">PID out</span><span class="v">{pidText}</span></div>
      <div class="line"><span class="ik">duty</span><span class="v">{dutyText}</span></div>
      <progress value="{dutyPermille}" max="1000" width="16" />
    </div>
  </div>
</div><div class="legend">TIP °C</div></div>
<style>
  self { flex-shrink: 0; white-space: pre; }
  .readout { display: flex; }
  .big-col { display: flex; flex-direction: column; width: 26; flex-shrink: 0; margin-right: 3; }
  .big-col.two { width: 19; margin-right: 1; }
  .big { font-weight: bold; white-space: pre; }
  .load { color: var(--bright); }
  .side { display: flex; flex-direction: column; flex-grow: 1; min-width: 0; }
  .ik { width: 10; flex-shrink: 0; color: var(--muted); }
  .cold { color: var(--accent); }
  .warm { color: var(--warn); }
  .on-set { color: var(--ok); }
  .blink { color: var(--warn); font-weight: bold; }
)html";
}   // namespace Html

class IronCard : public rtxui::Component<IronCard> {
public:
    std::string tipBig;
    std::string tipCls{"cold"};
    std::string bigCls;   // "two" with two arms
    std::string load;     // "104 W  12.2 A"
    std::string spread;
    bool        hasB{};   // tweezers' arm B
    std::string tipBBig;
    std::string tipBCls;
    std::string loadB;
    std::string setText{"-"};
    std::string knobText{"-"};
    std::string knobCls;
    std::string posText{"-"};
    std::string posCls{"muted"};
    std::string heaterText{"off"};
    std::string heaterCls{"muted"};
    std::string pidText{"-"};
    std::string dutyText{"-"};
    int         dutyPermille{};

    IronCard() {
        Import("tipBig", &IronCard::tipBig);
        Import("tipCls", &IronCard::tipCls);
        Import("bigCls", &IronCard::bigCls);
        Import("load", &IronCard::load);
        Import("spread", &IronCard::spread);
        Import("hasB", &IronCard::hasB);
        Import("tipBBig", &IronCard::tipBBig);
        Import("tipBCls", &IronCard::tipBCls);
        Import("loadB", &IronCard::loadB);
        Import("setText", &IronCard::setText);
        Import("knobText", &IronCard::knobText);
        Import("knobCls", &IronCard::knobCls);
        Import("posText", &IronCard::posText);
        Import("posCls", &IronCard::posCls);
        Import("heaterText", &IronCard::heaterText);
        Import("heaterCls", &IronCard::heaterCls);
        Import("pidText", &IronCard::pidText);
        Import("dutyText", &IronCard::dutyText);
        Import("dutyPermille", &IronCard::dutyPermille);
    }

    std::string_view view{Look::viewOf<Html::ironCard, Look::cardLooks, Look::styleEnd>};
};

// -- ToolsCard --------------------------------------------------------------------------------------------------------

struct ToolLine {
    std::string cls;   // "marked": the selected one
    std::string where;
    std::string what;
    std::string whatCls;
    std::string detail;

    bool operator==(ToolLine const&) const = default;
};

inline void Fields(ToolLine const&   t,
                   rtxui::FieldSink& out) {
    out("cls", t.cls);
    out("where", t.where);
    out("what", t.what);
    out("whatCls", t.whatCls);
    out("detail", t.detail);
}

namespace Html {
    inline constexpr char toolsCard[] = R"html(
<div class="card"><div class="frame">
  <for each="{rows}" as="r"><div class="pick {r.cls}" onclick="Pick({$index})"><span class="w-where">{r.where}</span><span class="w-what {r.whatCls}">{r.what}</span><span class="w-detail">{r.detail}</span></div></for>
  <div class="line"><span class="{hintCls}">{hint}</span></div>
</div><div class="legend">TOOLS</div></div>
<style>
  self { flex-shrink: 0; white-space: pre; }
  .w-where { width: 11; flex-shrink: 0; }
  .w-what { width: 19; flex-shrink: 0; }
  .w-detail { flex-grow: 1; min-width: 0; overflow: hidden; color: var(--muted); }
)html";
}   // namespace Html

class ToolsCard : public rtxui::Component<ToolsCard> {
public:
    std::vector<ToolLine> rows;
    std::string           hint;
    std::string           hintCls{"dim"};
    Picked                picked;   // a click on rows[i]

    ToolsCard() {
        Import("rows", &ToolsCard::rows);
        Import("hint", &ToolsCard::hint);
        Import("hintCls", &ToolsCard::hintCls);
        Import("Pick", [this](std::string const& arg) { call(picked, arg); });
    }

    std::string_view view{
      Look::viewOf<Html::toolsCard, Look::cardLooks, Look::rowLooks, Look::styleEnd>};
};

// -- EventsCard -------------------------------------------------------------------------------------------------------

namespace Html {
    inline constexpr char eventsCard[] = R"html(
<div class="card"><div class="frame">
  <for each="{rows}" as="d"><div class="line"><span class="when">{d.key}</span><span class="v {d.cls}">{d.value}</span></div></for>
</div><div class="legend">EVENTS (station time)</div></div>
<style>
  self { flex-shrink: 0; white-space: pre; }
  .when { width: 10; flex-shrink: 0; color: var(--dim); }
)html";
}   // namespace Html

class EventsCard : public rtxui::Component<EventsCard> {
public:
    std::vector<KeyValue> rows;

    EventsCard() { Import("rows", &EventsCard::rows); }

    std::string_view view{Look::viewOf<Html::eventsCard, Look::cardLooks, Look::styleEnd>};
};

// -- ChartCard --------------------------------------------------------------------------------------------------------

namespace Html {
    // the graphs' runs are plain elements shown inline (`td`, as uc_log's log): a `<span>` is an RTXUI component, and
    // a few hundred of them cost every render millions of instructions (kvasir-printer rtxui.md)
    inline constexpr char chartCard[] = R"html(
<div class="card grow"><div class="frame grow">
  <div class="tools"><for each="{shown}" as="g"><button class="{g.cls}" onclick="Show({$index})">{g.text}<span class="key">{g.key}</span></button></for></div>
  <div class="tools"><for each="{windows}" as="w"><button class="{w.cls}" onclick="Pick({$index})">{w.text}<span class="key">{w.key}</span></button></for></div>
  <div class="chart"><for each="{runs}" as="r"><td class="{r.cls}">{r.text}</td></for></div>
</div><div class="legend">GRAPHS</div></div>
<style>
  self { display: flex; flex-direction: column; flex-grow: 1; min-height: 0; white-space: pre; }
  .card.grow { display: flex; flex-direction: column; flex-grow: 1; min-height: 0; }
  .frame.grow { flex-grow: 1; min-height: 0; }
  td { display: inline; }
  .chart { white-space: pre; overflow: hidden; flex-shrink: 0; }
  .axis { color: var(--dim); }
  .tip { color: var(--hot); }
)html";
}   // namespace Html

class ChartCard : public rtxui::Component<ChartCard> {
public:
    std::vector<Chip>
      shown;   // the graphs below the temperature, each on or off; how the arms are shown
    std::vector<Chip> windows;   // 15 s .. 2 min, the shown one on
    std::vector<Run>  runs;      // every graph, its head line first
    Picked            toggled;   // a click on shown[i]
    Picked            picked;    // a click on windows[i]

    ChartCard() {
        Import("shown", &ChartCard::shown);
        Import("windows", &ChartCard::windows);
        Import("runs", &ChartCard::runs);
        Import("Show", [this](std::string const& arg) { call(toggled, arg); });
        Import("Pick", [this](std::string const& arg) { call(picked, arg); });
    }

    std::string_view view{
      Look::viewOf<Html::chartCard, Look::cardLooks, Look::buttonLooks, Look::styleEnd>};
};

// -- TuneCard ---------------------------------------------------------------------------------------------------------

namespace Html {
    inline constexpr char tuneCard[] = R"html(
<div class="card"><div class="frame">
  <div class="line"><div class="note">a click marks a row, a second one sets it</div><div class="keep {storeCls}">{storeText}</div></div>
  <div class="line dim"><span class="t-name">  name</span><span class="t-value">value</span><span class="t-range">range (default)</span></div>
  <for each="{rows}" as="r"><div class="pick {r.cls}" onclick="Pick({$index})"><span class="t-name">{r.name}</span><span class="t-value">{r.value}</span><span class="t-range">{r.range}</span></div></for>
  <div class="tools gap"><for each="{edit}" as="b"><button class="{b.cls}" onclick="Edit({$index})">{b.text}<span class="key">{b.key}</span></button></for></div>
  <div class="tools"><for each="{store}" as="b"><button class="{b.cls}" onclick="Store({$index})">{b.text}<span class="key">{b.key}</span></button></for></div>
  <span class="wrap muted">{help}</span>
  <span class="wrap {answerCls}">{answer}</span>
</div><div class="legend">TUNING</div></div>
<style>
  self { flex-shrink: 0; white-space: pre; }
  .note { flex-grow: 1; flex-shrink: 1; min-width: 0; overflow: hidden; color: var(--dim); }
  .keep { flex-shrink: 0; margin-left: 1; }
  .t-name { width: 17; flex-shrink: 0; }
  .t-value { width: 18; flex-shrink: 0; }
  .t-range { flex-grow: 1; min-width: 0; overflow: hidden; color: var(--muted); }
  .gap { margin-top: 1; }
)html";
}   // namespace Html

class TuneCard : public rtxui::Component<TuneCard> {
public:
    std::string          storeText;
    std::string          storeCls{"muted"};
    std::vector<TuneRow> rows;
    std::vector<Chip>    edit;    // step, set, default
    std::vector<Chip>    store;   // store, defaults, defaults to flash
    std::string          help;
    std::string          answer;
    std::string          answerCls{"muted"};
    Picked               picked;   // a click on rows[i]
    Picked               edited;   // a click on edit[i]
    Picked               stored;   // a click on store[i]

    TuneCard() {
        Import("storeText", &TuneCard::storeText);
        Import("storeCls", &TuneCard::storeCls);
        Import("rows", &TuneCard::rows);
        Import("edit", &TuneCard::edit);
        Import("store", &TuneCard::store);
        Import("help", &TuneCard::help);
        Import("answer", &TuneCard::answer);
        Import("answerCls", &TuneCard::answerCls);
        Import("Pick", [this](std::string const& arg) { call(picked, arg); });
        Import("Edit", [this](std::string const& arg) { call(edited, arg); });
        Import("Store", [this](std::string const& arg) { call(stored, arg); });
    }

    std::string_view view{
      Look::
        viewOf<Html::tuneCard, Look::cardLooks, Look::buttonLooks, Look::rowLooks, Look::styleEnd>};
};

// -- TextCard ---------------------------------------------------------------------------------------------------------

namespace Html {
    inline constexpr char textCard[] = R"html(
<div class="card"><div class="frame">
  <if condition="{hasTools}"><div class="tools"><span class="dim">{note}</span><span class="fill"></span><for each="{tools}" as="b"><button class="{b.cls}" onclick="Press({$index})">{b.text}<span class="key">{b.key}</span></button></for></div></if>
  <for each="{rows}" as="d"><div class="line"><span class="k">{d.key}</span><span class="v {d.cls}">{d.value}</span></div></for>
</div><div class="legend">{legend}</div></div>
<style>
  self { flex-shrink: 0; white-space: pre; }
)html";
}   // namespace Html

class TextCard : public rtxui::Component<TextCard> {
public:
    std::string           legend;
    std::string           note;   // dimmed, left of the tools
    bool                  hasTools{};
    std::vector<Chip>     tools;
    std::vector<KeyValue> rows;
    Picked                pressed;   // a click on tools[i]

    TextCard() {
        Import("legend", &TextCard::legend);
        Import("note", &TextCard::note);
        Import("hasTools", &TextCard::hasTools);
        Import("tools", &TextCard::tools);
        Import("rows", &TextCard::rows);
        Import("Press", [this](std::string const& arg) { call(pressed, arg); });
    }

    std::string_view view{
      Look::viewOf<Html::textCard, Look::cardLooks, Look::buttonLooks, Look::styleEnd>};
};

// -- SuspectsCard -----------------------------------------------------------------------------------------------------

namespace Html {
    inline constexpr char suspectsCard[] = R"html(
<div class="card"><div class="frame">
  <if condition="{hasBanner}"><span class="banner">{banner}</span></if>
  <for each="{lines}" as="l"><span class="wrap {l.cls}">{l.text}</span></for>
</div><div class="legend {legendCls}">SUSPECTS</div></div>
<style>
  self { flex-shrink: 0; white-space: pre; }
  .banner { white-space: pre-wrap; flex-shrink: 0; background-color: var(--danger); color: var(--bright);
            font-weight: bold; }
  .head { color: var(--bad); font-weight: bold; }
)html";
}   // namespace Html

class SuspectsCard : public rtxui::Component<SuspectsCard> {
public:
    bool             hasBanner{};
    std::string      banner;
    std::vector<Run> lines;   // cls "head": a finding; "": what it can mean
    std::string      legendCls;

    SuspectsCard() {
        Import("hasBanner", &SuspectsCard::hasBanner);
        Import("banner", &SuspectsCard::banner);
        Import("lines", &SuspectsCard::lines);
        Import("legendCls", &SuspectsCard::legendCls);
    }

    std::string_view view{Look::viewOf<Html::suspectsCard, Look::cardLooks, Look::styleEnd>};
};

// -- OutputsCard ------------------------------------------------------------------------------------------------------

namespace Html {
    inline constexpr char outputsCard[] = R"html(
<div class="card grow"><div class="frame grow">
  <span class="wrap muted">A click on an output's button forces it to the other level, the next one back; free gives it back to the station. While any is forced the station does not heat by itself. Sent again every 1 s with a 2 s hold: a dead tui leaves all released within 2 s.</span>
  <div class="line dim gap"><span class="o-name">  output</span><span class="o-pin"></span><span class="o-btn">this tui</span><span class="o-st">station</span><span class="o-lv">pin</span><span class="o-free"></span><span class="o-part">part</span></div>
  <for each="{rows}" as="r"><div class="pick {r.cls}" onclick="Pick({$index})"><span class="o-name">{r.name}</span><span class="o-pin">{r.pin}</span><span class="o-btn"><button class="{r.buttonCls}" onclick="Toggle({$index})">{r.button}</button></span><span class="o-st">{r.station}</span><span class="o-lv {r.levelCls}">{r.level}</span><span class="o-free"><if condition="{r.freeable}"><button class="toggle" onclick="Free({$index})">free</button></if></span><span class="o-part">{r.part}</span></div></for>
  <div class="tools gap"><for each="{tools}" as="b"><button class="{b.cls}" onclick="Press({$index})">{b.text}<span class="key">{b.key}</span></button></for></div>
  <span class="wrap {answerCls} gap">{answer}</span>
  <span class="wrap muted">{keepalive}</span>
  <if condition="{hasHeat}"><span class="heat">{heat}</span></if>
</div><div class="legend debug">DEBUG: OUTPUTS BY HAND</div></div>
<style>
  self { display: flex; flex-direction: column; flex-grow: 1; min-height: 0; white-space: pre; }
  .card.grow { display: flex; flex-direction: column; flex-grow: 1; min-height: 0; }
  .frame.grow { flex-grow: 1; min-height: 0; }
  .gap { margin-top: 1; }
  .o-name { width: 12; flex-shrink: 0; }
  .o-pin { width: 5; flex-shrink: 0; color: var(--muted); }
  .o-btn { width: 15; flex-shrink: 0; }
  .o-st { width: 8; flex-shrink: 0; color: var(--muted); }
  .o-lv { width: 5; flex-shrink: 0; }
  .o-free { width: 7; flex-shrink: 0; }
  .o-part { flex-grow: 1; min-width: 0; overflow: hidden; color: var(--dim); }
  .heat { white-space: pre-wrap; flex-shrink: 0; margin-top: 1; background-color: var(--danger); color: var(--bright);
          font-weight: bold; }
)html";
}   // namespace Html

class OutputsCard : public rtxui::Component<OutputsCard> {
public:
    std::vector<OutRow> rows;
    std::vector<Chip>   tools;   // release all, back to the station
    std::string         answer;
    std::string         answerCls{"muted"};
    std::string         keepalive;
    bool                hasHeat{};
    std::string         heat;      // the heater circuit closed by the force
    Picked              picked;    // a click on a row (marks it)
    Picked              toggled;   // a click on rows[i]'s button
    Picked              freed;     // a click on rows[i]'s free
    Picked              pressed;   // a click on tools[i]

    OutputsCard() {
        Import("rows", &OutputsCard::rows);
        Import("tools", &OutputsCard::tools);
        Import("answer", &OutputsCard::answer);
        Import("answerCls", &OutputsCard::answerCls);
        Import("keepalive", &OutputsCard::keepalive);
        Import("hasHeat", &OutputsCard::hasHeat);
        Import("heat", &OutputsCard::heat);
        Import("Pick", [this](std::string const& arg) { call(picked, arg); });
        Import("Toggle", [this](std::string const& arg) { call(toggled, arg); });
        Import("Free", [this](std::string const& arg) { call(freed, arg); });
        Import("Press", [this](std::string const& arg) { call(pressed, arg); });
    }

    std::string_view view{Look::viewOf<Html::outputsCard,
                                       Look::cardLooks,
                                       Look::buttonLooks,
                                       Look::rowLooks,
                                       Look::styleEnd>};
};

// -- KeyLine ----------------------------------------------------------------------------------------------------------

namespace Html {
    inline constexpr char keyLine[] = R"html(
<div class="bar"><for each="{keys}" as="c"><span class="hint" onclick="Run({$index})"><span class="key">{c.key}</span> {c.text}</span></for></div>
<style>
  self { height: 1; flex-shrink: 0; white-space: pre; }
  .bar { display: flex; height: 1; width: 100%; min-width: 0; white-space: pre; overflow: hidden; padding-left: 1;
         background-color: var(--surface); color: var(--muted); user-select: none; }
  .hint { flex-shrink: 0; padding: 0 1; }
  .hint:hover { background-color: var(--hover); color: var(--ink); }
  .key { color: var(--key); font-weight: bold; }
  .hint:hover .key { color: var(--ink); }
)html";
}   // namespace Html

class KeyLine : public rtxui::Component<KeyLine> {
public:
    std::vector<Chip> keys;
    Picked            run;   // a click on keys[i]

    KeyLine() {
        Import("keys", &KeyLine::keys);
        Import("Run", [this](std::string const& arg) { call(run, arg); });
    }

    std::string_view view{Look::viewOf<Html::keyLine, Look::styleEnd>};
};

// -- ValueDialog ------------------------------------------------------------------------------------------------------

struct DialogRow {
    std::string text;
    std::string detail;

    bool operator==(DialogRow const&) const = default;
};

inline void Fields(DialogRow const&  r,
                   rtxui::FieldSink& out) {
    out("text", r.text);
    out("detail", r.detail);
}

namespace Html {
    // uc_log's Dialog (rtx/Dialog.hpp): over a backdrop a click on which closes it, the box in a layer above it that
    // lets clicks through to the backdrop (pointer-events none) but its own; the ✕, the field, what is wrong with it,
    // the choices (a click takes one into the field), a hint, Cancel and the answer
    inline constexpr char valueDialog[] = R"html(
<if condition="{open}">
  <div class="backdrop" onclick="Close" oncontextmenu="Close"></div>
  <div class="layer"><div class="box">
    <div class="head"><span class="title">{title}</span><span class="close" onclick="Close"> ✕ </span></div>
    <span class="about">{about}</span>
    <input class="query" value="{query}" autofocus="" select_on_focus="true"/>
    <if condition="{hasError}"><div class="error">{error}</div></if>
    <div class="list"><for each="{rows}" as="r"><div class="row" onclick="Pick({$index})"><span class="text">{r.text}</span><span class="detail">{r.detail}</span></div></for></div>
    <div class="foot"><span class="hint">{hint}</span><for each="{buttons}" as="b"><span class="button {b.cls}" onclick="Press({$index})">{b.text}<span class="key">{b.key}</span></span></for></div>
  </div></div>
</if>
<style>
  self { position: absolute; top: 0; left: 0; white-space: pre; }
  .backdrop { position: fixed; top: 0; left: 0; width: 100%; height: 100%; z-index: 100;
              background-color: var(--backdrop); }
  .layer { position: fixed; top: 0; left: 0; width: 100%; height: 100%; z-index: 101; display: flex;
           justify-content: center; align-items: center; pointer-events: none; }
  .box { pointer-events: auto; display: flex; flex-direction: column; width: 64; border: round; padding: 0 1;
         border-color: var(--accent); background-color: var(--surface); color: var(--text); }
  .head { display: flex; height: 1; flex-shrink: 0; white-space: pre; user-select: none; }
  .title { flex-grow: 1; overflow: hidden; font-weight: bold; color: var(--accent); }
  .close { flex-shrink: 0; color: var(--muted); }
  .close:hover { background-color: var(--hover); color: var(--ink); }
  .about { white-space: pre-wrap; flex-shrink: 0; color: var(--muted); }
  .query { flex-shrink: 0; width: 100%; margin-top: 1; background-color: var(--field); color: var(--bright); }
  .error { flex-shrink: 0; color: var(--bad); }
  .list { flex-shrink: 0; margin-top: 1; }
  .row { display: flex; height: 1; white-space: pre; overflow: hidden; user-select: none; }
  .row:hover { background-color: var(--hover-row); }
  .text { width: 20; flex-shrink: 0; }
  .detail { flex-grow: 1; color: var(--dim); }
  .foot { display: flex; height: 1; flex-shrink: 0; margin-top: 1; white-space: pre; user-select: none; }
  .hint { flex-grow: 1; overflow: hidden; color: var(--dim); }
  .button { flex-shrink: 0; margin-left: 1; padding: 0 1; background-color: var(--action); color: var(--bright); }
  .button.go { background-color: var(--go); }
  .button:hover { background-color: var(--hover); color: var(--ink); }
  .button .key { color: var(--key); }
  .button:hover .key { color: var(--ink); }
)html";
}   // namespace Html

/// One value asked for over the window: the App fills it and takes its keys (Enter: the answer, Escape: cancel); the
/// field is two-way bound (it changes without telling anybody: the App reads it).
class ValueDialog : public rtxui::Component<ValueDialog> {
public:
    bool                   open{false};
    std::string            title;
    std::string            about;
    std::string            query;   // two-way bound to the field
    std::string            error;
    std::vector<DialogRow> rows;   // choices: a click takes one into the field
    std::string            hint;
    std::vector<Chip>      buttons;   // [0] Cancel, [1] the answer
    Picked                 picked;    // a click on rows[i]
    Picked                 pressed;   // a click on buttons[i]
    std::function<void()>  closed;    // a click beside the box, or its ✕

    ValueDialog() {
        Import("open", &ValueDialog::open);
        Import("title", &ValueDialog::title);
        Import("about", &ValueDialog::about);
        Import("query", &ValueDialog::query);
        Import("error", &ValueDialog::error);
        Import("hasError", &ValueDialog::hasError);
        Import("rows", &ValueDialog::rows);
        Import("hint", &ValueDialog::hint);
        Import("buttons", &ValueDialog::buttons);
        Import("Pick", [this](std::string const& arg) { call(picked, arg); });
        Import("Press", [this](std::string const& arg) { call(pressed, arg); });
        Import("Close", [this] {
            if(closed) { closed(); }
        });
    }

    /// The error line only while it says something.
    bool Digest() override {
        if(hasError == error.empty()) { hasError = !error.empty(); }
        return Component<ValueDialog>::Digest();
    }

    std::string_view view{Look::viewOf<Html::valueDialog, Look::styleEnd>};

private:
    bool hasError{false};
};

}   // namespace Tui::View
