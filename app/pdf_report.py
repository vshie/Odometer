"""Generate PDF report for Odometer data."""
import io
import html
from datetime import datetime
from typing import Any, Dict, List, Optional

from reportlab.lib import colors
from reportlab.lib.pagesizes import letter
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.lib.units import inch
from reportlab.platypus import Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle


def _fmt_time(minutes: int) -> str:
    if minutes <= 0:
        return "0m"
    days = minutes // (60 * 24)
    hours = (minutes % (60 * 24)) // 60
    mins = minutes % 60
    parts = []
    if days:
        parts.append(f"{days}d")
    if hours:
        parts.append(f"{hours}h")
    parts.append(f"{mins}m")
    return " ".join(parts)


def _fmt_dist(meters: float) -> str:
    if not meters or meters < 0:
        return "-"
    if meters >= 1000:
        return f"{meters / 1000:.2f} km"
    return f"{meters:.0f} m"


def _fmt_sea(session: Dict) -> str:
    """Median wave height and mean period over the session's AUTO time, e.g. '0.3 m 5 s', with the GPS + IMU figure
    including long swell on a second line when it adds to it."""
    hs = session.get("sea_hs_med")
    if hs is None:
        return "no AUTO" if session.get("sea_checked") else "-"
    period = session.get("sea_tm02_med") or session.get("sea_tp_med")
    text = f"{hs:.1f} m {period:.0f} s" if period else f"{hs:.1f} m"
    swell, tp_swell = session.get("sea_hs_swell_med"), session.get("sea_tp_swell_med")
    if swell is not None and swell >= hs + 0.05:
        text += f"\nswell {swell:.1f} m" + (f" {tp_swell:.0f} s" if tp_swell else "")
    return text


def _fmt_iso(iso_str: Optional[str]) -> str:
    if not iso_str:
        return "-"
    try:
        dt = datetime.fromisoformat(iso_str.replace("Z", "+00:00"))
        return dt.strftime("%Y-%m-%d %H:%M")
    except Exception:
        return iso_str


def _fmt_iso_compact(iso_str: Optional[str]) -> str:
    """Compact format for table cells to prevent overflow."""
    if not iso_str:
        return "-"
    try:
        dt = datetime.fromisoformat(iso_str.replace("Z", "+00:00"))
        return dt.strftime("%m/%d %H:%M")
    except Exception:
        return iso_str


def generate_report(
    vehicle_name: str,
    stats: Dict[str, Any],
    maintenance: List[Dict],
    thrusters: Dict[str, Any],
    accessories: List[Dict],
    missions: List[Dict],
    current_mission: Optional[Dict],
) -> bytes:
    """Generate a PDF report and return as bytes."""
    buffer = io.BytesIO()
    doc = SimpleDocTemplate(
        buffer,
        pagesize=letter,
        rightMargin=inch,
        leftMargin=inch,
        topMargin=inch,
        bottomMargin=inch,
    )
    styles = getSampleStyleSheet()
    title_style = ParagraphStyle(
        "ReportTitle",
        parent=styles["Heading1"],
        fontSize=18,
        spaceAfter=12,
    )
    heading_style = ParagraphStyle(
        "SectionHeading",
        parent=styles["Heading2"],
        fontSize=12,
        spaceBefore=12,
        spaceAfter=6,
    )
    story = []

    story.append(Paragraph("Odometer Report", title_style))
    story.append(Paragraph(f"Generated: {datetime.now().strftime('%Y-%m-%d %H:%M')}", styles["Normal"]))
    story.append(Spacer(1, 12))

    # Vehicle
    name = vehicle_name or "Unnamed Vehicle"
    story.append(Paragraph("Vehicle", heading_style))
    story.append(Paragraph(name, styles["Normal"]))
    story.append(Spacer(1, 8))

    # Usage stats
    story.append(Paragraph("Usage", heading_style))
    usage_data = [
        ["Total Uptime", _fmt_time(stats.get("total_minutes", 0))],
        ["Armed", _fmt_time(stats.get("armed_minutes", 0))],
        ["Disarmed", _fmt_time(stats.get("disarmed_minutes", 0))],
        ["Dive Time", _fmt_time(stats.get("dive_minutes", 0))],
        ["Battery Swaps", str(stats.get("battery_swaps", 0))],
        ["Startups", str(stats.get("startups", 0))],
        ["Voltage", f"{stats.get('last_voltage', 0):.1f} V"],
        ["Lifetime Energy", f"{stats.get('total_wh_consumed', 0):.1f} Wh"],
        ["Total Distance", _fmt_dist(stats.get("total_distance_m", 0))],
    ]
    mode_minutes = stats.get("mode_minutes") or {}
    if mode_minutes:
        mode_str = ", ".join(f"{m}: {_fmt_time(int(v))}" for m, v in mode_minutes.items())
        usage_data.append(["Flight Modes", mode_str])
    t = Table(usage_data, colWidths=[2 * inch, 2 * inch])
    t.setStyle(TableStyle([
        ("GRID", (0, 0), (-1, -1), 0.5, colors.grey),
        ("BACKGROUND", (0, 0), (-1, 0), colors.lightgrey),
    ]))
    story.append(t)
    story.append(Spacer(1, 12))

    # Usage sessions (all missions with max PWM)
    all_sessions = []
    if current_mission and current_mission.get("start_time"):
        cm = {**current_mission, "status": "Active", "hard_use": False}
        all_sessions.append(cm)
    all_sessions.extend([{**m, "status": "Done"} for m in missions])
    if all_sessions:
        story.append(Paragraph("Usage Sessions", heading_style))
        # Sea state (boats, from the autopilot logs) only once there is some
        show_sea = any(s.get("sea_checked") for s in all_sessions)
        rows = [["Start", "End", "Start V", "End V", "Ah", "Dist", "Max A", "Max m/s", "Hard use"] + (["Sea"] if show_sea else [])]
        for s in all_sessions:
            start_iso = s.get("start_time")
            end_iso = s.get("end_time")
            if s.get("status") == "Active":
                end_disp = "Now"
            else:
                end_disp = _fmt_iso_compact(end_iso)
            rows.append([
                _fmt_iso_compact(start_iso),
                end_disp,
                f"{s.get('start_voltage', 0):.1f}",
                f"{s.get('end_voltage', 0):.1f}",
                f"{s.get('total_ah', 0):.2f}",
                _fmt_dist(s.get("distance_m", 0)),
                f"{s.get('max_current_a', 0):.2f}" if s.get("max_current_a") else "-",
                f"{s.get('max_speed', 0):.2f}" if s.get("max_speed") else "-",
                "Yes" if s.get("hard_use") else "-",
            ] + ([_fmt_sea(s)] if show_sea else []))
        if show_sea:
            # Narrower dates make room for two-line sea cells ("swell ...") within the 6.5 in text width
            widths = [0.95, 0.95, 0.5, 0.5, 0.45, 0.55, 0.45, 0.55, 0.6, 1.0]
        else:
            widths = [1.2, 1.2, 0.5, 0.5, 0.45, 0.55, 0.45, 0.5, 0.45]
        t = Table(rows, colWidths=[w * inch for w in widths])
        t.setStyle(TableStyle([
            ("GRID", (0, 0), (-1, -1), 0.5, colors.grey),
            ("BACKGROUND", (0, 0), (-1, 0), colors.lightgrey),
            ("FONTSIZE", (0, 0), (-1, -1), 9),
        ]))
        story.append(t)
        story.append(Spacer(1, 8))

    # Hard-use highlights
    hard_use_missions = [m for m in missions if m.get("hard_use")]
    if hard_use_missions:
        story.append(Paragraph("Hard-Use Sessions", heading_style))
        story.append(Paragraph("Sessions with peak current over the vehicle's limit (70 A ROV, 22 A boat) "
                               "or a motor above 80% throttle for more than 20% of armed time:", styles["Normal"]))
        for m in hard_use_missions[:10]:
            armed_s = m.get('armed_s', 0) or 0
            throttle = f", {100 * (m.get('high_throttle_s', 0) or 0) / armed_s:.0f}% of armed time above 80% throttle" if armed_s else ""
            story.append(Paragraph(
                f"• {_fmt_iso(m.get('start_time'))} – {_fmt_iso(m.get('end_time'))} "
                f"(max {m.get('max_current_a', 0):.1f} A{throttle})",
                styles["Normal"],
            ))
        story.append(Spacer(1, 8))

    # Thrusters
    if thrusters.get("thruster_count", 0) > 0:
        story.append(Paragraph("Thrusters / Motors", heading_style))
        unit = thrusters.get("layout", {}).get("unit", "thruster")
        rows = [["#", "Run Time", "Avg Throttle"]]
        for t in thrusters.get("thrusters", []):
            rows.append([
                str(t.get("id", "")),
                _fmt_time(t.get("run_minutes", 0)),
                f"{t['avg_throttle_pct']:.0f}%" if t.get("avg_throttle_pct") else "-",
            ])
        t = Table(rows, colWidths=[0.8 * inch, 1.2 * inch, 1.2 * inch])
        t.setStyle(TableStyle([
            ("GRID", (0, 0), (-1, -1), 0.5, colors.grey),
            ("BACKGROUND", (0, 0), (-1, 0), colors.lightgrey),
        ]))
        story.append(t)
        story.append(Spacer(1, 8))

    # Accessories
    if accessories:
        story.append(Paragraph("Accessories", heading_style))
        rows = [["Name", "Ch", "Run Time", "Avg PWM (us)"]]
        for a in accessories:
            rows.append([
                a.get("name", ""),
                str(a.get("channel", "")),
                _fmt_time(a.get("run_minutes", 0)),
                str(a.get("avg_pwm_armed", 0) or "-"),
            ])
        t = Table(rows, colWidths=[1.5 * inch, 0.5 * inch, 1 * inch, 1 * inch])
        t.setStyle(TableStyle([
            ("GRID", (0, 0), (-1, -1), 0.5, colors.grey),
            ("BACKGROUND", (0, 0), (-1, 0), colors.lightgrey),
        ]))
        story.append(t)
        story.append(Spacer(1, 8))

    # Maintenance
    story.append(Paragraph("Maintenance Log", heading_style))
    if maintenance:
        rows = [["Date", "Event", "Details"]]
        for rec in maintenance[-20:]:
            details = rec.get("details", "") or ""
            details_escaped = html.escape(details).replace("\n", "<br/>")
            rows.append([
                _fmt_iso(rec.get("timestamp", "")),
                rec.get("event_type", ""),
                Paragraph(details_escaped, ParagraphStyle("Details", parent=styles["Normal"], fontSize=9)),
            ])
        t = Table(rows, colWidths=[1.4 * inch, 1.1 * inch, 3.5 * inch])
        t.setStyle(TableStyle([
            ("GRID", (0, 0), (-1, -1), 0.5, colors.grey),
            ("BACKGROUND", (0, 0), (-1, 0), colors.lightgrey),
            ("VALIGN", (0, 0), (-1, -1), "TOP"),
        ]))
        story.append(t)
    else:
        story.append(Paragraph("No maintenance records.", styles["Normal"]))

    doc.build(story)
    return buffer.getvalue()
