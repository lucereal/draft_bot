"""cadski.checks — Automated DFM linting, G-code parsing & contact-sheet rendering (v1.0)."""
from .dfm_lint import DFMFinding, DFMLintResult, lint_mesh, lint_step_or_mesh, parse_gcode_report
from .render_sheet import render_contact_sheet

__all__ = [
    "DFMFinding",
    "DFMLintResult",
    "lint_mesh",
    "lint_step_or_mesh",
    "parse_gcode_report",
    "render_contact_sheet",
]
