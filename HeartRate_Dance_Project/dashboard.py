"""
dashboard.py -- browser dashboard for the heart-rate responsive garment.

    python dashboard.py            # opens http://127.0.0.1:8050
    python dashboard.py --sim      # no hardware: connect to the built-in simulator to try it out

Connect (WiFi / USB / Simulator), calibrate the corset once, choose a trial and press Start.
Each trial is saved to data/<date>/<time>_<trial>.csv (+ .json with settings and metrics),
and one line per trial is added to data/summary.csv.
"""

import argparse
import threading
import webbrowser

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots
from dash import ALL, Dash, Input, Output, State, ctx, dcc, html, no_update

import garment as g

ctl = g.Controller()

# ----------------------------------------------------------------------------- settings form
NUM, TEXT, BOOL = "num", "text", "bool"
CHOICES = {
    "fsr_source": [("pullup", "D2/D3 internal pull-ups (jumpers)"),
                   ("analog", "A0/A1 own pull-ups (experimental)"),
                   ("external", "External resistors to 5 V")],
    "fsr_wiring": [("to_gnd", "sensor to GND (pressing lowers reading)"),
                   ("to_vcc", "sensor to 5 V (pressing raises reading)")],
    "fsr_model": [("c10", "C10 curve R = A·F^-B (kΩ, grams)"), ("fsr402", "Interlink FSR 402 curve")],
    "ramp_dirs": [("both", "up and down"), ("up", "up only"), ("down", "down only")],
    "led_wave": [("colour", "Colour wave (A → B)"), ("brightness", "Brightness wave (colour A only)"),
                 ("both", "Colour + brightness wave")],
}
# key: (label, kind, min, max)
FIELDS = {
    "hr_low": ("HR low (bpm)", NUM, 30, 200), "hr_high": ("HR high (bpm)", NUM, 40, 220),
    "corset_speed_dps": ("Corset max move speed (deg/s)", NUM, 2, 260),
    "corset_accel": ("Corset accel (×100 steps/s²)", NUM, 1, 254),
    "corset_torque_pct": ("Corset torque limit (%)", NUM, 5, 100),
    "arm_rpm_low": ("Arm rpm at HR low", NUM, 0, 300), "arm_rpm_high": ("Arm rpm at HR high", NUM, 0, 300),
    "arm_max_rpm": ("Arm speed limit (rpm)", NUM, 0, 49),
    "arm_accel": ("Arm accel (×100 steps/s²)", NUM, 1, 254),
    "arm_torque_pct": ("Arm torque limit (%)", NUM, 5, 100),
    "arm_reverse": ("Reverse arm direction", BOOL, None, None),
    "led_on": ("LEDs on", BOOL, None, None),
    "led_wave": ("Wave type", "choice", None, None),
    "led_color_a": ("Colour A (#RRGGBB)", TEXT, None, None),
    "led_color_b": ("Colour B (#RRGGBB, colour waves only)", TEXT, None, None),
    "led_brightness": ("Brightness (0-255)", NUM, 0, 255),
    "led_wave_deg": ("Wave offset per jewel (deg)", NUM, 0, 359),
    "led_depth_pct": ("Brightness dip (%, brightness waves only)", NUM, 0, 100),
    "led_beats_per_pulse": ("Heartbeats per pulse", NUM, 0.25, 8),
    "led_max_ma": ("LED current cap (mA)", NUM, 100, 3000),
    "max_servo_ma": ("Max total servo current (mA)", NUM, 200, 10000),
    "min_voltage": ("Min supply voltage (V)", NUM, 0, 12),
    "max_temp_c": ("Max servo temperature (°C)", NUM, 30, 75),
    "corset_overload_pct": ("Corset overload trip (% load, 0 = off)", NUM, 0, 100),
    "watchdog_ms": ("Watchdog (ms without set-point)", NUM, 200, 5000),
    "fsr_source": ("Divider resistor", "choice", None, None),
    "fsr_pullup_L": ("Left pull-up (Ω)", NUM, 3000, 200000),
    "fsr_pullup_R": ("Right pull-up (Ω)", NUM, 3000, 200000),
    "fsr_wiring": ("Wiring (external only)", "choice", None, None),
    "fsr_r_fixed": ("External resistor (Ω)", NUM, 100, 1e7),
    "fsr_model": ("Conversion", "choice", None, None),
    "fsr_a": ("A (kΩ), datasheet 194.46", NUM, 0.001, 1e6), "fsr_b": ("B, datasheet 0.665", NUM, 0.05, 5),
    "fsr_range_g": ("Sensor rated range (g); above = flagged", NUM, 10, 1e6),
    "force_avg_n": ("Averaging: last N samples (1 = off, 20 = 1 s)", NUM, 1, 100),
    "motor_avg_n": ("Plot averaging, arm speed + loads: last N samples (1 = off)", NUM, 1, 100),
    "steady_values": ("Heart rates (bpm, comma separated)", TEXT, None, None),
    "steady_hold_s": ("Hold each (s)", NUM, 5, 3600),
    "step_base": ("Baseline (bpm)", NUM, 30, 220), "step_values": ("Step to (bpm, comma separated)", TEXT, None, None),
    "step_pre_s": ("Before step (s)", NUM, 0, 600), "step_hold_s": ("Step held (s)", NUM, 1, 3600),
    "step_post_s": ("After step (s)", NUM, 0, 600),
    "ramp_low": ("Low (bpm)", NUM, 30, 220), "ramp_high": ("High (bpm)", NUM, 30, 220),
    "ramp_slopes": ("Slopes (bpm/s, comma separated)", TEXT, None, None),
    "ramp_dirs": ("Directions", "choice", None, None),
    "ramp_pre_s": ("Before ramp (s)", NUM, 0, 600), "ramp_total_s": ("Trial length (s)", NUM, 10, 3600),
    "ex_rest": ("Resting HR (bpm)", NUM, 30, 220), "ex_target": ("Exercise HR (bpm)", NUM, 30, 220),
    "ex_onset_s": ("Exercise onset (s)", NUM, 0, 3600), "ex_tau_on": ("τ onset (s)", NUM, 0.5, 600),
    "ex_recovery_s": ("Recovery onset (s)", NUM, 0, 7200), "ex_tau_off": ("τ recovery (s)", NUM, 0.5, 600),
    "ex_total_s": ("Trial length (s)", NUM, 10, 7200),
    "noise_bpm": ("Noise ± bpm", NUM, 0, 15), "settle_s": ("Settle before t = 0 (s)", NUM, 0, 120),
    "rest_between_s": ("Rest between trials (s)", NUM, 0, 600), "repeats": ("Repeats of each", NUM, 1, 20),
    "label": ("Label for file names", TEXT, None, None),
    "firebase_url": ("Firebase database URL", TEXT, None, None),
}
TRIAL_FIELDS = {
    "steady": ["steady_values", "steady_hold_s"],
    "step": ["step_base", "step_values", "step_pre_s", "step_hold_s", "step_post_s"],
    "ramp": ["ramp_low", "ramp_high", "ramp_slopes", "ramp_dirs", "ramp_pre_s", "ramp_total_s"],
    "exercise": ["ex_rest", "ex_target", "ex_onset_s", "ex_tau_on", "ex_recovery_s", "ex_tau_off", "ex_total_s"],
}
TRIAL_NAMES = {"steady": "1 · Steady state", "step": "2 · Step", "ramp": "3 · Ramp",
               "exercise": "4 · Synthetic exercise (exponential)"}

from plots import C1, C2, C3, TGT, make_figure       # the 5-row chart, shared with plot_trial.py


def field(key):
    label, kind, lo, hi = FIELDS[key]
    v = ctl.s[key]
    fid = {"type": "set", "key": key}
    if kind == BOOL:
        comp = dcc.Checklist(id=fid, options=[{"label": " " + label, "value": "on"}],
                             value=["on"] if v else [], className="check")
        return html.Div(comp, className="row")
    if kind == "choice":
        comp = dcc.Dropdown(id=fid, options=[{"label": l, "value": k} for k, l in CHOICES[key]],
                            value=v, clearable=False, className="dd")
    elif kind == NUM:
        comp = dcc.Input(id=fid, type="number", value=v, debounce=True, className="inp")
    else:
        comp = dcc.Input(id=fid, type="text", value=v, debounce=True, className="inp wide")
    return html.Div([html.Label(label), comp], className="row")


def panel(title, children, open_=False):
    return html.Details([html.Summary(title)] + children, open=open_, className="panel")


def gather(values, ids):
    new, errors = {}, []
    for v, i in zip(values, ids):
        key = i["key"]
        label, kind, lo, hi = FIELDS[key]
        if kind == BOOL:
            new[key] = bool(v)
        elif kind == NUM:
            if v is None:
                errors.append(f"{label}: needs a number")
                continue
            v = float(v)
            if not lo <= v <= hi:
                errors.append(f"{label}: {v:g} is outside {lo:g}-{hi:g}")
                continue
            new[key] = int(v) if key in ("repeats", "led_brightness", "led_wave_deg", "corset_accel", "arm_accel", "force_avg_n", "motor_avg_n") else v
        else:
            new[key] = v if v is not None else ""
    for k in ("led_color_a", "led_color_b"):
        try:
            g.hex_rgb(new.get(k, ctl.s[k]))
        except ValueError as e:
            errors.append(str(e))
    if (new.get("led_wave", ctl.s["led_wave"]) in ("brightness", "both")
            and new.get("led_depth_pct", ctl.s["led_depth_pct"]) <= 0):
        errors.append("Brightness dip must be above 0 for a brightness wave (e.g. 80 = dims to 20 % between pulses)")
    if new.get("hr_low", ctl.s["hr_low"]) >= new.get("hr_high", ctl.s["hr_high"]):
        errors.append("HR low must be below HR high")
    return new, errors


# ----------------------------------------------------------------------------- layout
app = Dash(__name__, title="Heart-rate garment")

conn_panel = panel("Connection", [
    dcc.RadioItems(id="conn-mode", value=ctl.s["conn_mode"], inline=True, className="radio",
                   options=[{"label": " WiFi ", "value": "wifi"}, {"label": " USB ", "value": "usb"},
                            {"label": " Simulator ", "value": "sim"}]),
    html.Div([html.Label("Arduino IP (blank = find it)"),
              dcc.Input(id="wifi-host", type="text", value=ctl.s["wifi_host"], className="inp wide"),
              html.Button("Find", id="btn-find", className="btn")], className="row", id="wifi-row"),
    html.Div([html.Label("Serial port"),
              dcc.Dropdown(id="serial-port", options=[], value=ctl.s["serial_port"] or None, className="dd"),
              html.Button("↻", id="btn-ports", className="btn")], className="row", id="usb-row"),
    html.Div([html.Button("Connect", id="btn-connect", className="btn primary"),
              html.Button("Disconnect", id="btn-disconnect", className="btn")], className="btns"),
], open_=True)

trial_panel = panel("Run trials", [
    dcc.Dropdown(id="trial-kind", value="steady", clearable=False, className="dd",
                 options=[{"label": v, "value": k} for k, v in TRIAL_NAMES.items()]),
    *[html.Div([field(k) for k in keys], id=f"tp-{kind}") for kind, keys in TRIAL_FIELDS.items()],
    html.Hr(),
    *[field(k) for k in ("settle_s", "rest_between_s", "repeats", "noise_bpm", "label")],
    html.Div([html.Button("Start", id="btn-start", className="btn primary"),
              html.Button("Abort", id="btn-abort", className="btn")], className="btns"),
    html.Div(id="trial-progress", className="progress"),
], open_=True)

live_panel = panel("Live heart rate (manual / smartwatch)", [
    dcc.RadioItems(id="source", value="idle", inline=True, className="radio",
                   options=[{"label": " Off ", "value": "idle"}, {"label": " Manual slider ", "value": "manual"},
                            {"label": " Smartwatch ", "value": "watch"}]),
    html.Label("Manual heart rate (bpm)"),
    dcc.Slider(id="manual-hr", min=40, max=180, step=1, value=ctl.s["manual_hr"],
               marks={v: str(v) for v in range(40, 181, 20)}, tooltip={"placement": "bottom"}),
    field("firebase_url"),
    html.Div([html.Button("Start recording", id="btn-rec", className="btn"),
              html.Button("Stop recording", id="btn-recstop", className="btn")], className="btns"),
])

map_panel = panel("Heart rate → garment", [
    *[field(k) for k in ("hr_low", "hr_high", "corset_speed_dps", "corset_accel", "corset_torque_pct",
                         "arm_rpm_low", "arm_rpm_high", "arm_max_rpm", "arm_accel", "arm_torque_pct",
                         "arm_reverse", "motor_avg_n")],
    html.Div(id="map-note", className="note"),
])

cal_panel = panel("Corset calibration", [
    html.P("With no trial running: jog until the corset is at its relaxed start position and press "
           "Set neutral. Then jog in the tightening (clockwise) direction to the safe maximum on the "
           "mannequin and press Set max. The max (travel) is saved; neutral must be set again after "
           "every power-up of the servos, with the corset relaxed.", className="note"),
    html.Div([html.Button(f"{d:+g}°", id={"type": "jog", "deg": d}, className="btn small")
              for d in (-90, -10, -2, 2, 10, 90)], className="btns"),
    html.Div([html.Button("Set neutral here", id="btn-neutral-here", className="btn"),
              html.Button("Set max here", id="btn-max-here", className="btn")], className="btns"),
    html.Details([html.Summary("More"),
                  html.Div([html.Button("Release torque", id="btn-tq-off", className="btn"),
                            html.Button("Enable torque", id="btn-tq-on", className="btn")], className="btns")]),
    html.Div(id="cal-readout", className="note"),
])

led_panel = panel("LEDs", [field(k) for k in ("led_on", "led_wave", "led_color_a", "led_color_b", "led_brightness",
                                               "led_wave_deg", "led_depth_pct", "led_beats_per_pulse",
                                               "led_max_ma")] +
                  [html.Div(id="led-swatch", className="swatch")])

safety_panel = panel("Safety limits (enforced on the Arduino)", [
    field(k) for k in ("max_servo_ma", "min_voltage", "max_temp_c", "corset_overload_pct", "watchdog_ms")])

force_panel = panel("Force sensors", [
    field("fsr_source"), field("fsr_pullup_L"), field("fsr_pullup_R"),
    html.Details([
        html.Summary("Calibrate the pull-ups (once per board)"),
        html.P("The Arduino's internal pull-ups are only roughly specified, so measure them: unplug a force sensor, "
               "put your known resistor between that analog pin and GND (keep any D2/D3 jumper), wait 2 s, press "
               "the button for that side, then reconnect the sensor.", className="note"),
        html.Div([html.Label("Known resistor (Ω)"),
                  dcc.Input(id="cal-known", type="number", value=10000, className="inp")], className="row"),
        html.Div([html.Button("Calibrate left (A0)", id="btn-cal-L", className="btn"),
                  html.Button("Calibrate right (A1)", id="btn-cal-R", className="btn")], className="btns"),
        html.Div(id="cal-msg", className="note"),
    ]),
    html.Hr(),
    *[field(k) for k in ("fsr_wiring", "fsr_r_fixed", "fsr_model", "fsr_a", "fsr_b", "fsr_range_g", "force_avg_n")],
    html.Div(id="force-readout", className="note"),
])

left = html.Div([
    conn_panel, trial_panel, live_panel, map_panel, cal_panel, led_panel, safety_panel, force_panel,
    html.Button("Apply settings", id="btn-apply", className="btn primary block"),
], className="left")

TILES = [("hr", "Heart rate", "bpm"), ("force", "Max force", "N"), ("corset", "Corset", "°"),
         ("arm", "Arm", "rpm"), ("volt", "Supply", "V"), ("amps", "Servo current", "A"), ("led", "LED limit", "%")]

right = html.Div([
    html.Div([html.Div([html.Div(lbl, className="tl"), html.Div("–", id=f"tile-{k}", className="tv"),
                        html.Div(unit, className="tu")], className="tile") for k, lbl, unit in TILES],
             className="tiles"),
    html.Div([
        dcc.RadioItems(id="view", value="live", inline=True, className="radio",
                       options=[{"label": " Live ", "value": "live"}, {"label": " Last trial ", "value": "last"}]),
        dcc.Dropdown(id="window", value=120, clearable=False, className="dd small",
                     options=[{"label": f"last {m}", "value": s} for m, s in
                              (("1 min", 60), ("2 min", 120), ("5 min", 300), ("15 min", 900), ("30 min", 1800))]),
        dcc.Checklist(id="pause", options=[{"label": " Pause charts", "value": "p"}], value=[], className="check"),
    ], className="chartbar"),
    dcc.Graph(id="chart", config={"displaylogo": False}, style={"height": "900px"}),
    html.H3("Trial results"),
    html.Div(id="results"),
    html.H3("Event log"),
    html.Div(id="events", className="events"),
], className="right")

header = html.Div([
    html.Div("Heart-rate responsive garment", className="title"),
    html.Div(id="conn-status", className="pill"),
    html.Div(id="fault-banner"),
    html.Div(id="msg", className="msg"),
    html.Div([html.Button("Reset fault", id="btn-reset", className="btn"),
              html.Button("Go neutral", id="btn-goneutral", className="btn"),
              html.Button("EMERGENCY STOP", id="btn-estop", className="btn estop")], className="hbtns"),
], className="header")

app.layout = html.Div([header, html.Div([left, right], className="main"),
                       dcc.Interval(id="tick", interval=500), dcc.Store(id="dummy")])

app.index_string = """<!DOCTYPE html><html><head>{%metas%}<title>{%title%}</title>{%favicon%}{%css%}
<style>
body{font-family:-apple-system,Segoe UI,Helvetica,Arial,sans-serif;margin:0;background:#f4f4f2;color:#191919;font-size:13px}
.header{display:flex;align-items:center;gap:12px;padding:8px 14px;background:#fff;border-bottom:1px solid #ddd;position:sticky;top:0;z-index:10}
.title{font-weight:600;font-size:16px}.hbtns{margin-left:auto;display:flex;gap:6px}
.pill{padding:3px 10px;border-radius:12px;background:#eee;color:#444}
.pill.ok{background:#dff3e6;color:#11602b}.pill.bad{background:#fde2e2;color:#8a1010}
.fault{background:#b3261e;color:#fff;padding:4px 10px;border-radius:4px;font-weight:600}
.msg{color:#8a1010;max-width:520px}
.main{display:flex;gap:12px;padding:12px}.left{width:390px;flex:none}.right{flex:1;min-width:0}
.panel{background:#fff;border:1px solid #ddd;border-radius:6px;margin-bottom:8px;padding:6px 10px}
.panel>summary{font-weight:600;cursor:pointer;padding:4px 0}
.row{display:flex;align-items:center;gap:6px;margin:4px 0}.row label{flex:1;color:#444}
.inp{width:90px;padding:3px}.inp.wide{width:170px}.dd{min-width:170px;flex:1}.dd.small{width:140px;flex:none;min-width:0}
.btns{display:flex;gap:6px;margin:6px 0;flex-wrap:wrap}
.btn{padding:5px 10px;border:1px solid #bbb;background:#fafafa;border-radius:4px;cursor:pointer}
.btn:hover{background:#eee}.btn.primary{background:#257de0;color:#fff;border-color:#1d63b3}
.btn.block{width:100%;padding:8px}.btn.small{padding:3px 8px}
.btn.estop{background:#b3261e;color:#fff;border-color:#7d1a15;font-weight:700;padding:7px 16px}
.note{color:#555;font-size:12px}.warn{color:#9a5b00}
.tiles{display:flex;gap:8px;flex-wrap:wrap}.tile{background:#fff;border:1px solid #ddd;border-radius:6px;padding:6px 12px;min-width:100px}
.tl{color:#666;font-size:11px}.tv{font-size:24px;font-weight:600;font-variant-numeric:tabular-nums}.tu{color:#666;font-size:11px}
.chartbar{display:flex;gap:12px;align-items:center;margin:8px 0}
.progress{margin-top:6px;font-weight:600}
.events{background:#fff;border:1px solid #ddd;border-radius:6px;padding:6px;max-height:220px;overflow:auto;font-family:Menlo,monospace;font-size:11px}
table.res{border-collapse:collapse;background:#fff;font-size:11px;width:100%}
table.res td,table.res th{border:1px solid #ddd;padding:3px 5px;text-align:right;white-space:nowrap}
table.res th{background:#f0f0f0}
.swatch{display:flex;gap:4px;margin:6px 0}.swatch div{width:40px;height:16px;border-radius:3px;border:1px solid #ccc}
</style></head><body>{%app_entry%}<footer>{%config%}{%scripts%}{%renderer%}</footer></body></html>"""


# ----------------------------------------------------------------------------- callbacks
@app.callback(Output("wifi-row", "style"), Output("usb-row", "style"), Input("conn-mode", "value"))
def _mode_rows(mode):
    return ({} if mode == "wifi" else {"display": "none"}), ({} if mode == "usb" else {"display": "none"})


@app.callback(Output("serial-port", "options"), Input("btn-ports", "n_clicks"), Input("conn-mode", "value"))
def _ports(_, __):
    return [{"label": label, "value": dev} for dev, label in g.list_serial_ports()]


@app.callback(*[Output(f"tp-{k}", "style") for k in TRIAL_FIELDS], Input("trial-kind", "value"))
def _trial_fields(kind):
    return [{} if k == kind else {"display": "none"} for k in TRIAL_FIELDS]


@app.callback(Output("dummy", "data"), Input("source", "value"), Input("manual-hr", "value"))
def _source(source, hr):
    if hr is not None:
        ctl.s["manual_hr"] = float(hr)
    if ctx.triggered_id == "source":
        err = ctl.set_source(source)
        if err:
            ctl.log(err)
    return None


@app.callback(
    Output("msg", "children"), Output("wifi-host", "value"), Output("source", "value"),
    Input("btn-connect", "n_clicks"), Input("btn-disconnect", "n_clicks"), Input("btn-find", "n_clicks"),
    Input("btn-estop", "n_clicks"), Input("btn-reset", "n_clicks"), Input("btn-goneutral", "n_clicks"),
    Input("btn-start", "n_clicks"), Input("btn-abort", "n_clicks"), Input("btn-apply", "n_clicks"),
    Input("btn-rec", "n_clicks"), Input("btn-recstop", "n_clicks"),
    Input({"type": "jog", "deg": ALL}, "n_clicks"),
    Input("btn-neutral-here", "n_clicks"), Input("btn-max-here", "n_clicks"),
    Input("btn-tq-off", "n_clicks"), Input("btn-tq-on", "n_clicks"),
    State("conn-mode", "value"), State("wifi-host", "value"), State("serial-port", "value"),
    State("trial-kind", "value"),
    State({"type": "set", "key": ALL}, "value"), State({"type": "set", "key": ALL}, "id"),
    prevent_initial_call=True,
)
def _actions(*args):
    mode, host, port, kind, values, ids = args[-6:]
    b = ctx.triggered_id
    if b is None or not ctx.triggered[0].get("value"):
        return no_update, no_update, no_update
    host_out, src_out = no_update, no_update

    def apply():
        new, errors = gather(values, ids)
        if errors:
            return "Not applied: " + "; ".join(errors)
        ctl.update_settings(new)
        return ""

    msg = ""
    if b == "btn-connect":
        target = (host or "").strip() if mode == "wifi" else (port or "")
        if mode == "usb":
            ctl.s["serial_port"] = port or ""
        ok, info = ctl.connect(mode, target)
        msg = "" if ok else f"Could not connect: {info}"
        host_out = ctl.s["wifi_host"] if mode == "wifi" else no_update
    elif b == "btn-disconnect":
        ctl.disconnect()
        src_out = "idle"
    elif b == "btn-find":
        hits = g.discover()
        if hits:
            host_out = hits[0][0]
            msg = "Found: " + ", ".join(h for h, _ in hits)
        else:
            msg = "No garment answered (same network? WiFi joined? IP is on the Arduino's LED matrix)"
    elif b == "btn-estop":
        ctl.estop()
        src_out = "idle"
    elif b == "btn-reset":
        ctl.reset_fault()
    elif b == "btn-goneutral":
        ctl.go_neutral()
        src_out = "idle"
    elif b == "btn-apply":
        msg = apply() or "Settings applied"
    elif b == "btn-start":
        msg = apply()
        if not msg:
            msg = ctl.start_trials(kind)
            src_out = "idle"
    elif b == "btn-abort":
        ctl.abort_trials("aborted by user")
    elif b == "btn-rec":
        msg = ctl.start_recording()
    elif b == "btn-recstop":
        ctl.stop_recording()
    elif isinstance(b, dict) and b.get("type") == "jog":
        msg = ctl.jog(b["deg"])
    elif b == "btn-neutral-here":
        msg = ctl.set_neutral_here()
    elif b == "btn-max-here":
        msg = ctl.set_max_here()
    elif b in ("btn-tq-off", "btn-tq-on"):
        msg = ctl.torque(b == "btn-tq-on")
    return msg, host_out, src_out


@app.callback(
    Output("cal-msg", "children"),
    Output({"type": "set", "key": "fsr_pullup_L"}, "value"), Output({"type": "set", "key": "fsr_pullup_R"}, "value"),
    Input("btn-cal-L", "n_clicks"), Input("btn-cal-R", "n_clicks"), State("cal-known", "value"),
    prevent_initial_call=True,
)
def _calibrate_pullup(_, __, known):
    side = "L" if ctx.triggered_id == "btn-cal-L" else "R"
    if not known or not 100 <= float(known) <= 1e6:
        return "Enter the known resistor's value in ohms", no_update, no_update
    err = ctl.calibrate_pullup(side, float(known))
    if err:
        return err, no_update, no_update
    rp = ctl.s[f"fsr_pullup_{side}"]
    msg = f"{'Left' if side == 'L' else 'Right'} pull-up = {rp / 1000:.1f} kΩ, saved. Reconnect the sensor."
    return msg, (rp if side == "L" else no_update), (rp if side == "R" else no_update)


def _fmt(v, nd=1):
    if v is None or (isinstance(v, float) and not np.isfinite(v)):
        return "–"
    return f"{v:.{nd}f}"


def _downsample(rows, n=1500):
    if len(rows) <= n:
        return rows
    k = int(np.ceil(len(rows) / n))
    return rows[::k]




@app.callback(
    Output("conn-status", "children"), Output("conn-status", "className"), Output("fault-banner", "children"),
    *[Output(f"tile-{k}", "children") for k, _, _ in TILES],
    Output("trial-progress", "children"), Output("chart", "figure"), Output("results", "children"),
    Output("events", "children"), Output("map-note", "children"), Output("cal-readout", "children"),
    Output("led-swatch", "children"), Output("force-readout", "children"),
    Input("tick", "n_intervals"), State("view", "value"), State("window", "value"), State("pause", "value"),
)
def _refresh(_, view, window, pause):
    s = ctl.s
    # status
    if not ctl.connected:
        status, cls = "Not connected", "pill"
    elif not ctl.telemetry_ok():
        status, cls = f"{ctl.link.name}: no data", "pill bad"
    else:
        flags = ctl.latest.get("flags", 0)
        motors = ("corset ok" if flags & g.FLAG_M1 else "corset ✗") + " · " + ("arm ok" if flags & g.FLAG_M2 else "arm ✗")
        status, cls = f"{ctl.link.name} · {motors}" + ("" if flags & g.FLAG_TORQUE else " · torque OFF"), "pill ok"
    fault = html.Div(f"FAULT: {ctl.fault_text or ctl.fault_code} — press Reset fault", className="fault") \
        if ctl.fault_code else ""
    L = ctl.latest if ctl.telemetry_ok() else {}
    amps = (abs(L.get("corset_current_mA", 0)) + abs(L.get("arm_current_mA", 0))) / 1000 if L else None
    tiles = [_fmt(ctl.hr_now, 0) if ctl.hr_now else "–", _fmt(L.get("force_max_N")), _fmt(L.get("corset_pos_deg")),
             _fmt(L.get("arm_speed_avg_rpm")), _fmt(L.get("supply_V")), _fmt(amps, 2),
             _fmt(L.get("led_limit_pct"), 0) if L else "–"]
    # trial progress
    st = ctl.trial_status()
    if st is None:
        prog = f"Live source: {ctl.source}" + (" · recording" if ctl.recorder else "") if ctl.source != "idle" or ctl.recorder else ""
    elif st["phase"] == "rest":
        prog = f"Trial {st['index']}/{st['count']} done, garment back to neutral · next in {max(0, st['rest_left']):.0f} s"
    else:
        prog = (f"Trial {st['index']}/{st['count']}: {st['name']} · "
                + ("settling" if st["phase"] == "settle" else f"{st['t']:.0f} / {st['duration']:.0f} s"))
    # chart
    fig = no_update
    if not pause:
        if view == "last" and ctl.last_trial_data:
            d = ctl.last_trial_data["data"]
            idx = np.arange(len(d["t_s"]))
            if len(idx) > 2000:
                idx = idx[::int(np.ceil(len(idx) / 2000))]
            fig = make_figure(d["t_s"][idx], lambda k: d[k][idx], f"time in trial (s) — {ctl.last_trial_data['name']}")
        else:
            rows = _downsample(ctl.window(window))
            if rows:
                t_end = rows[-1]["t"]
                x = [r["t"] - t_end for r in rows]
            else:
                x = []
            fig = make_figure(x, lambda k: [r.get(k) for r in rows], "seconds before now")
    # results table
    res = list(ctl.results)
    if res:
        cols = ["time", "trial", "status"]
        extra = []
        for r in res:
            for k in r:
                if k not in cols + extra + ["file"]:
                    extra.append(k)
        table = html.Table([html.Tr([html.Th(c) for c in cols + extra])] +
                           [html.Tr([html.Td(str(r.get(c, "")) if r.get(c) is not None else "") for c in cols + extra])
                            for r in res[:15]], className="res")
        results = html.Div([table, html.Div(f"Files: {g.Path(res[0]['file']).parent}", className="note")],
                           style={"overflowX": "auto"})
    else:
        results = html.Div("No trials yet.", className="note")
    events = [html.Div(f"{t}  {txt}") for t, txt in list(ctl.events)[:60]]
    # mapping note
    sat = g.arm_saturation_bpm(s)
    notes = []
    if sat is not None and sat <= s["hr_high"]:
        notes.append(html.Div(
            f"⚠ Arm speed is limited to {s['arm_max_rpm']:g} rpm, so it stops increasing above "
            f"{max(sat, s['hr_low']):.0f} bpm" if sat > -1e9 else
            f"⚠ Arm speed limit {s['arm_max_rpm']:g} rpm is below the rpm asked for at {s['hr_low']:g} bpm: "
            "the arm will run at the same speed for every heart rate. The STS3215 reaches about 45 rpm at 7.4 V; "
            "lower 'Arm rpm at HR low/high' (e.g. 15 and 40).", className="warn"))
    if s["corset_calibrated"]:
        full = g.steps_to_deg(abs(s["corset_travel"])) / max(1.0, s["corset_speed_dps"])
        txt = f"Corset: full travel takes {full:.1f} s at {s['corset_speed_dps']:g} deg/s."
        if full > s["rest_between_s"] or full > s["settle_s"] + 1:
            notes.append(html.Div(txt + " That is longer than the settle or rest time, so the corset may not be "
                                  "back at neutral when a trial starts: raise the move speed, settle or rest time.",
                                  className="warn"))
        else:
            notes.append(html.Div(txt))
    notes.append(html.Div(f"LED: one pulse every {s['led_beats_per_pulse']:g} beat(s): "
                          f"{60 / s['hr_low'] * s['led_beats_per_pulse']:.2f} s at {s['hr_low']:g} bpm, "
                          f"{60 / s['hr_high'] * s['led_beats_per_pulse']:.2f} s at {s['hr_high']:g} bpm"))
    # calibration
    pos = ctl.present_corset_steps()
    tr = s["corset_travel"]
    travel = (f"Travel {g.steps_to_deg(abs(tr)):.0f}° ({abs(tr) / g.STEPS_PER_REV:.2f} turns, saved)"
              if s["corset_calibrated"] else "Max not set: the corset will not move during trials")
    if pos is None:
        cal = travel
    elif ctl.neutral_ok():
        cal = (f"{travel} · neutral {s['corset_neutral']} · now {pos} steps ({g.corset_deg(pos, s):+.1f}°, "
               f"{g.corset_deg(pos, s) / 360:+.2f} turns)")
    else:
        cal = [html.Div("Neutral not set since the servos powered up: jog to the relaxed position and press "
                        "Set neutral here before running trials.", className="warn"),
               f"{travel} · now {pos} steps"]
    try:
        lo_a = 1 - s["led_depth_pct"] / 100 if s["led_wave"] != "colour" else 1
        b_col = s["led_color_a"] if s["led_wave"] == "brightness" else s["led_color_b"]
        sw = [html.Div(style={"background": s["led_color_a"], "opacity": max(lo_a, 0.08)}),
              html.Div(style={"background": b_col})]
    except Exception:
        sw = []
    return (status, cls, fault, *tiles, prog, fig, results, events, notes, cal, sw, _force_readout(L))


def _force_readout(L):
    """Live sensor check: raw ADC, resistance and force for each side."""
    if not L:
        return "Connect to see live readings."
    out = []
    for side, name in (("L", "Left (A0)"), ("R", "Right (A1)")):
        adc, r = L.get(f"adc_{side}"), L.get(f"R_{side}_kohm")
        f = L.get(f"force_{side}_raw_N")
        if adc is None:
            out.append(html.Div(f"{name}: no reading"))
            continue
        rtxt = "open (not pressed)" if r == float("inf") else ("?" if r is None or r != r else f"{r:.2f} kΩ")
        ftxt = "invalid: check wiring" if f is None or f != f else f"{f:.2f} N ({f / g.G_TO_N:.0f} g)"
        if L.get(f"force_{side}_over"):
            ftxt += " · OVER RATED RANGE (extrapolated)"
        out.append(html.Div(f"{name}: ADC {adc:.0f}/{ctl.adc_max} · R {rtxt} · {ftxt}"))
    s = ctl.s
    if s["fsr_source"] == "analog":
        out.append(html.Div("Experimental mode: with the sensor UNPLUGGED, a working pull-up reads ADC ≈ "
                            f"{ctl.adc_max} and 'open', steadily. If it wanders, the chip drops the pull-up in "
                            "analog mode: use the D2/D3 jumpers instead.", className="warn"))
    if s["fsr_source"] != "external":
        for k, n in (("L", "Left"), ("R", "Right")):
            if not s[f"fsr_pullup_cal_{k}"]:
                out.append(html.Div(f"⚠ {n} pull-up not calibrated: forces use {s[f'fsr_pullup_{k}'] / 1000:.1f} kΩ, "
                                    "a guess that may be off by 2× or more.", className="warn"))
    out.append(html.Div("Not pressed should read 'open'. A reading that wanders when nobody touches the sensor "
                        "means the pin is floating: check the jumpers / resistors, or the A0/A1 pull-up mode doesn't work on your board."))
    return out


def main():
    ap = argparse.ArgumentParser(description="Heart-rate responsive garment dashboard")
    ap.add_argument("--host", default="127.0.0.1", help="web address (0.0.0.0 = reachable from your network)")
    ap.add_argument("--port", type=int, default=8050)
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--sim", action="store_true", help="connect to the simulator at start-up")
    a = ap.parse_args()
    if a.sim:
        ctl.connect("sim")
    url = f"http://127.0.0.1:{a.port}"
    if not a.no_browser:
        threading.Timer(1.2, lambda: webbrowser.open(url)).start()
    print(f"Dashboard: {url}   (Ctrl+C to stop)")
    try:
        app.run(host=a.host, port=a.port, debug=False)
    finally:
        ctl.disconnect()


if __name__ == "__main__":
    main()
