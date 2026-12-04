"""StarPinguPilot: remote steering indicator (starpilot/mote).

A pill at the top centre while a Wii Remote is connected or armed: "Wii Remote - 2x Cancel to arm", "armed",
"steering", "armed - lost" (armed but stale: openpilot steers). A bar under the text shows the remote's tilt
(white) and the wheel target (green) while it steers. Every arm/disarm flashes the pill for a moment.
"""
import time

from openpilot.starpilot.ui.raylib import rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

FLASH_S = 1.2
GREEN = rl.Color(54, 200, 110, 255)
AMBER = rl.Color(240, 180, 40, 255)
GREY = rl.Color(40, 40, 40, 200)
WHITE = rl.Color(255, 255, 255, 255)


class MoteIndicator(Widget):
  def __init__(self):
    super().__init__()
    self._font = gui_app.font(FontWeight.SEMI_BOLD)
    self._arm_count = None
    self._flash_until = 0.

  def _render(self, rect: rl.Rectangle) -> None:
    sm = ui_state.sm
    if not sm.seen['starpilotLateralState']:
      return
    mote = sm['starpilotLateralState'].mote
    now = time.monotonic()
    if self._arm_count is not None and mote.armCount != self._arm_count:
      self._flash_until = now + FLASH_S
    self._arm_count = mote.armCount
    if not (mote.connected or mote.armed):
      return

    if mote.steering:
      text, color = "Wii steering", GREEN
    elif mote.armed and not mote.fresh:
      text, color = "Wii armed - lost", AMBER
    elif mote.armed and not mote.engaged:
      text, color = "Wii armed - cycle lateral to engage", AMBER
    elif mote.armed:
      text, color = "Wii armed", GREEN
    else:
      text, color = "Wii Remote - 2x Cancel to arm", WHITE
    text += f" - rake {mote.rakeDeg:.0f}" + (" dynamic" if mote.rakeDynamic else "")
    if mote.motionPlus:
      text += " - M+" if mote.gyroTrusted else " - M+?"

    size = 30
    tw = measure_text_cached(self._font, text, size).x
    w, h = tw + 48, 64
    x, y = rect.x + (rect.width - w) / 2, rect.y + 16
    bg = color if now < self._flash_until else GREY
    fg = rl.Color(20, 20, 20, 255) if now < self._flash_until else color
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, w, h), 0.5, 12, bg)
    rl.draw_text_ex(self._font, text, rl.Vector2(x + 24, y + 8), size, 0, fg)

    # tilt bar: +-90 deg of remote across the pill; target marker scaled to +-540 deg of wheel
    bar_y = y + h - 14
    cx = x + w / 2
    rl.draw_rectangle(int(x + 24), int(bar_y), int(w - 48), 4, rl.Color(255, 255, 255, 60))
    half = (w - 48) / 2
    rx = cx - max(-1., min(1., mote.remoteDeg / 90.)) * half  # left tilt draws left
    rl.draw_rectangle(int(rx - 3), int(bar_y - 4), 6, 12, WHITE)
    if mote.steering:
      tx = cx - max(-1., min(1., mote.targetDeg / 540.)) * half
      rl.draw_rectangle(int(tx - 2), int(bar_y - 6), 4, 16, GREEN)
