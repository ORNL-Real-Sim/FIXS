"""
gui/library.py - the map library's access status, and the steps to get access (#78).

LibraryPanel shows whether this machine can reach the Digital-Twin-Library (the GitHub
CLI is installed, signed in, and can list the releases) and offers the next step. The
checks are core.library_status, run off the UI thread through the window's run_async.
"""
import threading

from . import prefer_system_icu

prefer_system_icu()

from PySide6.QtCore import QObject, Qt, QTimer, QUrl, Signal  # noqa: E402
from PySide6.QtGui import QDesktopServices  # noqa: E402
from PySide6.QtWidgets import (QGridLayout, QHBoxLayout, QLabel, QPushButton,  # noqa: E402
                               QVBoxLayout, QWidget)

from . import core, style  # noqa: E402


class _Async(QObject):
    _done = Signal(object, object)

    def __init__(self):
        super().__init__()
        self._done.connect(lambda cb, res: cb(res))

    def run(self, fn, cb):
        def work():
            try:
                res = fn()
            except Exception as exc:
                res = exc
            self._done.emit(cb, res)
        threading.Thread(target=work, daemon=True).start()


_RUNNERS = []


def make_run_async():
    """A run_async(fn, cb) for use outside the main window: fn runs on a thread, cb gets
    its result (or the exception) on the UI thread."""
    r = _Async()
    _RUNNERS.append(r)
    return r.run


class LibraryPanel(QWidget):
    """Map library access: repo, gh installed, signed in, releases listable, with the
    buttons for whatever is missing. `run_async(fn, cb)` runs the checks off the UI
    thread. statusChanged(dict) carries core.library_status's answer after each check."""
    statusChanged = Signal(object)

    def __init__(self, run_async=None, engine=None, parent=None, check_now=True, heading=True):
        super().__init__(parent)
        self.run_async = run_async or make_run_async()
        self.engine = engine or core.ENGINE
        self.status = None
        self._login = None
        self._poll = QTimer(self, interval=2000)
        self._poll.timeout.connect(self._poll_login)

        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        if heading:
            lay.addWidget(style.heading("Map library", 1))
        self.intro = style.help_label(
            "Digital-twin maps come from a private GitHub repository. To download them you "
            "need the GitHub CLI (gh), signed in with a GitHub account that the FIXS team has "
            "given access to the library.")
        lay.addWidget(self.intro)
        grid = QGridLayout()
        grid.setColumnStretch(1, 1)
        grid.setHorizontalSpacing(8)
        self.rows = {}
        for i, key in enumerate(("gh", "signed_in", "can_list")):
            mark, text = QLabel(), QLabel()
            mark.setAlignment(Qt.AlignmentFlag.AlignTop | Qt.AlignmentFlag.AlignHCenter)
            mark.setMinimumWidth(mark.fontMetrics().horizontalAdvance("MM"))
            text.setWordWrap(True)
            text.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            grid.addWidget(mark, i, 0)
            grid.addWidget(text, i, 1)
            self.rows[key] = (mark, text)
        lay.addLayout(grid)
        self.detail = style.help_label("")
        self.detail.hide()
        lay.addWidget(self.detail)
        btns = QHBoxLayout()
        self.install_btn = QPushButton("Install GitHub CLI")
        self.install_btn.setToolTip(core.GH_INSTALL_URL)
        self.install_btn.clicked.connect(lambda: QDesktopServices.openUrl(QUrl(core.GH_INSTALL_URL)))
        self.login_btn = QPushButton("Sign in to GitHub…")
        self.login_btn.setToolTip("Opens a console window running: gh auth login --web -h github.com")
        self.login_btn.clicked.connect(self.sign_in)
        self.check_btn = QPushButton("Check again")
        self.check_btn.clicked.connect(self.check)
        for b in (self.install_btn, self.login_btn, self.check_btn):
            btns.addWidget(b)
        btns.addStretch(1)
        self._btns = btns
        lay.addLayout(btns)
        self._show(None)
        if check_now:
            self.check()

    def add_button(self, button):
        """Put a caller's button in the panel's button row (before the stretch)."""
        self._btns.insertWidget(self._btns.count() - 1, button)

    # ------------------------------------------------------------ checks
    def check(self):
        self.check_btn.setEnabled(False)
        self.check_btn.setText("Checking…")
        engine = self.engine
        self.run_async(lambda: core.library_status(engine=engine), self._checked)

    def _checked(self, st):
        self.check_btn.setEnabled(True)
        self.check_btn.setText("Check again")
        if isinstance(st, Exception):
            st = {"repo": None, "gh": None, "signed_in": None, "account": None,
                  "can_list": None, "releases": None, "detail": f"The check failed: {st}"}
        self.status = st
        self._show(st)
        self.statusChanged.emit(st)

    def ok(self):
        return bool(self.status and self.status.get("can_list"))

    def _show(self, st):
        ok_c, bad_c, mut = style.ok_color(self), style.bad_color(self), style.muted(self)

        def row(key, state, text):
            mark, lab = self.rows[key]
            sym, col = {True: ("✓", ok_c), False: ("✗", bad_c)}.get(state, ("–", mut))
            mark.setText(style.span(f"<b>{sym}</b>", col))
            lab.setText(text if state is not None else style.note(text, self))

        if st is None:
            row("gh", None, "GitHub CLI: checking…")
            row("signed_in", None, "Signed in to GitHub: checking…")
            row("can_list", None, "Library reachable: checking…")
            self.install_btn.hide()
            self.login_btn.hide()
            return
        repo = st.get("repo") or "the library"
        row("gh", bool(st.get("gh")), "GitHub CLI installed" if st.get("gh") else
            "GitHub CLI (gh) is not installed")
        if st.get("signed_in") is None:
            row("signed_in", None, "Signed in to GitHub: needs the GitHub CLI first")
        else:
            row("signed_in", st["signed_in"],
                (f"Signed in to GitHub as {st['account']}" if st.get("account") else "Signed in to GitHub")
                if st["signed_in"] else "Not signed in to GitHub")
        if st.get("can_list") is None:
            row("can_list", None, f"Library {repo}: needs a signed-in GitHub CLI")
        elif st["can_list"]:
            n = st.get("releases")
            row("can_list", True, f"Library {repo} reachable" + (f": {n} releases" if n is not None else ""))
        else:
            row("can_list", False, f"Library {repo} is not visible to this account")
        self.install_btn.setVisible(not st.get("gh"))
        self.login_btn.setVisible(bool(st.get("gh")) and not st.get("can_list"))
        self.login_btn.setText("Sign in to GitHub…" if not st.get("signed_in") else
                               "Sign in with another account…")
        if not st.get("gh") and st.get("repo"):
            detail = "Install it from cli.github.com, then press Check again."
        elif st.get("gh") and st.get("signed_in") is False:
            detail = ("Press Sign in to GitHub: a console window opens, shows a one-time code and "
                      "opens your browser. This panel checks again when that window closes.")
        elif st.get("signed_in") and st.get("can_list") is False:
            detail = (st.get("detail") or "") + (f" Ask the FIXS team to give your GitHub account "
                                                 f"read access to {repo}, then press Check again.")
        else:
            detail = st.get("detail") or ""
        self.detail.setText(detail.strip())
        self.detail.setVisible(bool(detail.strip()))

    # ------------------------------------------------------------ sign in
    def sign_in(self):
        try:
            self._login = core.open_gh_login()
        except (OSError, FileNotFoundError) as exc:
            self.detail.setText(f"Could not start gh: {exc}")
            self.detail.show()
            return
        self.detail.setText("Finish signing in in the console window that just opened (it "
                            "shows a one-time code and opens your browser). This panel checks "
                            "again when that window closes.")
        self.detail.show()
        self._poll.start()

    def _poll_login(self):
        if self._login is None or self._login.poll() is not None:
            self._poll.stop()
            self._login = None
            self.check()
