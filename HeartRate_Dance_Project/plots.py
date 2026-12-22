"""The dashboard's 5-row trial chart. Used by dashboard.py (live) and plot_trial.py (saved CSV files)."""

from plotly import graph_objects as go
from plotly.subplots import make_subplots

C1, C2, C3, TGT = "#257de0", "#f47230", "#00b894", "#8a8a8a"   # validated categorical slots 1-3, target grey


def make_figure(x, col, xtitle, every_x=False):
    """every_x: tick labels and title on every subplot's x axis (for saved plots), not just the bottom one."""
    fig = make_subplots(rows=5, cols=1, shared_xaxes=True, vertical_spacing=0.07 if every_x else 0.035,
                        subplot_titles=("Heart rate (bpm)", "Force (N)", "Corset position (° from neutral, + = tighter)",
                                        "Arm speed (rpm)", "Servo load (%)"))
    spec = [
        (1, [("hr_set_bpm", "signal", C1, None), ("hr_applied_bpm", "applied by Arduino", C2, "dot")]),
        (2, [("force_L_N", "left", C1, None), ("force_R_N", "right", C2, None), ("force_max_N", "max", C3, "dash")]),
        (3, [("corset_target_deg", "target", TGT, "dash"), ("corset_pos_deg", "measured", C1, None)]),
        (4, [("arm_target_rpm", "target", TGT, "dash"), ("arm_speed_avg_rpm", "measured", C1, None)]),
        (5, [("corset_load_avg_pct", "corset", C1, None), ("arm_load_avg_pct", "arm", C2, None)]),
    ]
    for row, traces in spec:
        for key, name, color, dash in traces:
            y = col(key)
            if "_avg_" in key and not any(v is not None and v == v for v in y):
                y = col(key.replace("_avg_", "_"))          # files from before the averaged columns: raw
            fig.add_trace(go.Scatter(x=x, y=y, name=name, mode="lines", legend=f"legend{row}" if row > 1 else "legend",
                                     line=dict(color=color, width=2, dash=dash),
                                     hovertemplate=f"{name}: %{{y:.2f}}<extra></extra>"), row=row, col=1)
    # over the sensor's rated range: the curve is extrapolated there, so mark those samples on the max line
    fmax, over = col("force_max_N"), col("force_max_over")
    y_over = [m if (o is not None and o == o and o >= 1) else None for m, o in zip(fmax, over)]
    if any(v is not None for v in y_over):
        fig.add_trace(go.Scatter(x=x, y=y_over, name="over rated range", mode="markers", legend="legend2",
                                 marker=dict(symbol="x", size=8, color="#191919"),
                                 hovertemplate="over rated range: %{y:.2f}<extra></extra>"), row=2, col=1)
    dom = [fig.layout[f"yaxis{'' if r == 1 else r}"].domain for r in range(1, 6)]
    for r in range(1, 6):
        fig.layout[f"legend{'' if r == 1 else r}"] = dict(x=1.0, y=dom[r - 1][1], xanchor="right", yanchor="top",
                                                          orientation="h", bgcolor="rgba(255,255,255,0.7)",
                                                          font=dict(size=11))
    fig.update_layout(margin=dict(l=55, r=15, t=30, b=40), plot_bgcolor="#fff", paper_bgcolor="#fff",
                      hovermode="x unified", uirevision="keep", font=dict(size=11))
    fig.update_xaxes(gridcolor="#eee", zeroline=False)
    fig.update_yaxes(gridcolor="#eee", zeroline=False)
    if every_x:
        fig.update_xaxes(showticklabels=True, title_text=xtitle, title_standoff=4, title_font=dict(size=11))
    else:
        fig.update_xaxes(title_text=xtitle, row=5, col=1)
    for a in fig.layout.annotations[:5]:          # the subplot titles
        a.update(x=0, xanchor="left", font=dict(size=12, color="#444"))
    return fig
