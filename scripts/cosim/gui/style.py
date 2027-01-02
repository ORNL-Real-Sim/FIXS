"""One look for every screen of the FIXS window: the base font size, readable secondary
text in both light and dark themes, captions, and help text.

Rules every screen follows (the audit in tests/Python/unit/test_gui_style.py checks them):
  * no small-tag in rich text and no font below BASE_PT - 1; secondary text is muted by
    colour, never by size,
  * colours come from the palette (muted(), accent()), never a fixed grey that vanishes
    on a dark background,
  * long text wraps or is elided with a tooltip; nothing is silently cut.
"""
from PySide6.QtCore import QEvent, QObject, Qt
from PySide6.QtGui import QColor, QFont, QPalette
from PySide6.QtWidgets import (QAbstractScrollArea, QAbstractSpinBox, QApplication, QComboBox, QLabel,
                               QSizePolicy)

BASE_PT = 10


FAMILIES = ("Segoe UI Variable Text", "Segoe UI", "Inter", "Noto Sans")


def apply(app):
    """Base font for the whole window: the platform's UI family, at least BASE_PT."""
    from PySide6.QtGui import QFontDatabase
    f = app.font()
    have = set(QFontDatabase.families())
    family = next((n for n in FAMILIES if n in have), None)
    if family:
        f.setFamily(family)
    if f.pointSizeF() < BASE_PT:
        f.setPointSizeF(BASE_PT)
    app.setFont(f)
    if getattr(app, "_fixs_wheel_guard", None) is None:
        app._fixs_wheel_guard = WheelGuard(app)
        app.installEventFilter(app._fixs_wheel_guard)


class WheelGuard(QObject):
    """The wheel over a drop-down or number box scrolls the panel around it; the value only
    changes by wheel once the field has been clicked."""

    FIELDS = (QComboBox, QAbstractSpinBox)

    def eventFilter(self, obj, ev):
        t = ev.type()
        if t == QEvent.Type.Polish and isinstance(obj, self.FIELDS):
            obj.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        elif t == QEvent.Type.Wheel and isinstance(obj, self.FIELDS) and not obj.hasFocus():
            area = obj.parentWidget()
            while area is not None and not isinstance(area, QAbstractScrollArea):
                area = area.parentWidget()
            if area is not None:
                QApplication.sendEvent(area.verticalScrollBar(), ev)
            return True
        return False


def _pal(widget=None):
    return widget.palette() if widget is not None else QApplication.palette()


def is_dark(widget=None):
    return _pal(widget).color(QPalette.ColorRole.Window).lightness() < 128


def _mix(a, b, t):
    return QColor(round(a.red() + (b.red() - a.red()) * t), round(a.green() + (b.green() - a.green()) * t),
                  round(a.blue() + (b.blue() - a.blue()) * t))


def muted(widget=None):
    """Secondary text: the text colour pulled 40 % toward the background."""
    p = _pal(widget)
    return _mix(p.color(QPalette.ColorRole.WindowText), p.color(QPalette.ColorRole.Window), 0.4)


def accent(widget=None):
    return _pal(widget).color(QPalette.ColorRole.Highlight)


def ok_color(widget=None):
    return QColor("#7bd88f" if is_dark(widget) else "#2e7d32")


def warn_color(widget=None):
    return QColor("#ffc266" if is_dark(widget) else "#9a5b00")


def bad_color(widget=None):
    return QColor("#ff7b7b" if is_dark(widget) else "#c62828")


def css(color):
    return color.name()


def span(text, color):
    """`text` in `color`, for rich-text labels."""
    return f"<span style='color:{color.name()}'>{text}</span>"


def note(text, widget=None):
    """Rich-text secondary words, same size as the text around them."""
    return span(text, muted(widget))


def caption(text):
    """A row or section caption: bold, muted, normal size."""
    lab = QLabel(text)
    f = lab.font()
    f.setWeight(QFont.Weight.DemiBold)
    lab.setFont(f)
    lab.setStyleSheet(f"color: {muted().name()};")
    return lab


def heading(text, delta=3):
    lab = QLabel(text)
    f = lab.font()
    f.setPointSizeF(f.pointSizeF() + delta)
    f.setWeight(QFont.Weight.DemiBold)
    lab.setFont(f)
    lab.setWordWrap(True)
    return lab


def help_label(text):
    """A wrapped, muted explanation that grows instead of being cut."""
    lab = QLabel(text)
    lab.setWordWrap(True)
    lab.setTextFormat(Qt.TextFormat.RichText)
    lab.setStyleSheet(f"color: {muted().name()};")
    lab.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Minimum)
    return lab


def wide_combo(box, min_chars=24):
    """A combo whose long item titles do not push the window wider: shown elided at the
    width it gets, full text in the popup and the tooltip."""
    box.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
    box.setMinimumContentsLength(min_chars)
    box.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
    box.view().setTextElideMode(Qt.TextElideMode.ElideNone)
    box.currentTextChanged.connect(lambda t: box.setToolTip(t))
    return box
