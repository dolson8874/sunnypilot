"""Compact adapters for the existing Defender updater; no programming logic."""
import time
import pyray as rl
from openpilot.selfdrive.ui.landrover.fpga import FpgaUpdateCard, connection_help
from openpilot.selfdrive.ui.mici.widgets.button import BigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import SettingDescriptionDialog
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import DialogResult
from openpilot.system.ui.widgets.button import Button
from openpilot.system.ui.widgets.nav_widget import NavWidget
from openpilot.system.ui.widgets.scroller import NavScroller


def text_lines(text, rect, size, color=rl.WHITE, max_lines=2, center=False):
  font = gui_app.font(FontWeight.MEDIUM)
  lines = [line for part in text.splitlines() for line in wrap_text(font, part, size, max(1, int(rect.width)))]
  for i, line in enumerate(lines[:max_lines]):
    if i == max_lines - 1 and len(lines) > max_lines:
      line = line[:max(0, len(line) - 3)] + '...'
    left = rect.x + max(0, (rect.width - measure_text_cached(font, line, size).x) / 2) if center else rect.x
    rl.draw_text_ex(font, line, rl.Vector2(left, rect.y + i * (size + 3)), size, 0, color)


class ConfirmUpdateMici(NavWidget):
  def __init__(self, device_name, callback):
    super().__init__()
    self.device_name, self.callback = device_name, callback
    self._accept = self._child(Button(lambda: tr('Start update'), click_callback=self.accept, font_size=22))
    self._cancel = self._child(Button(lambda: tr('Cancel'), click_callback=self.dismiss, font_size=22))

  def accept(self):
    self.dismiss(lambda: self.callback(DialogResult.CONFIRM))

  def _render(self, rect):
    rl.draw_rectangle_rec(rect, rl.Color(20, 22, 25, 255))
    x, width = rect.x + 12, rect.width - 24
    text_lines(tr('FPGA Firmware Update'), rl.Rectangle(x, rect.y + 10, width, 28), 24, max_lines=1)
    text_lines(self.device_name, rl.Rectangle(x, rect.y + 44, width, 48), 20)
    text_lines(tr('Remain Offroad and keep power connected. An interrupted write may require recovery.'),
               rl.Rectangle(x, rect.y + 98, width, 70), 20, max_lines=3)
    y = rect.y + rect.height - 48
    self._cancel.render(rl.Rectangle(x, y, (width - 12) / 2, 40))
    self._accept.render(rl.Rectangle(x + (width + 12) / 2, y, (width - 12) / 2, 40))


class DeviceChoiceMici(NavScroller):
  def __init__(self, title, options, selection, callback):
    super().__init__()
    self.selection, self.callback = selection, callback
    self.buttons = []
    for option in options:
      button = BigButton(title, option)
      button.set_click_callback(lambda value=option: self.choose(value))
      self.buttons.append(button)
    self._scroller.add_widgets(self.buttons)

  def choose(self, selection):
    self.selection = selection
    self.dismiss(lambda: self.callback(DialogResult.CONFIRM))


class FpgaPageMici(NavWidget):
  def __init__(self, params):
    super().__init__()
    self.controller = FpgaUpdateCard(params)
    self._start = self._child(Button(self.controller.action_text,
                                     click_callback=lambda: self.controller.confirm('program'), font_size=22))
    self._start.set_enabled(self.controller.can_program)
    self._help = self._child(Button(lambda: tr('Help'), click_callback=self.help, font_size=22))
    self._back = self._child(Button(lambda: tr('Back'), click_callback=self.dismiss, font_size=22))

  def help(self):
    details = connection_help() + '\n' + self.controller.details()
    gui_app.push_widget(SettingDescriptionDialog(tr('FPGA Firmware Update'), details))

  def show_event(self):
    super().show_event()
    self.controller.show_event()
    from openpilot.selfdrive.ui.ui_state import ui_state
    monitor = getattr(ui_state, 'defender_fpga', None)
    if monitor is not None:
      monitor.acknowledge('offroad')

  def hide_event(self):
    self.controller.hide_event()
    super().hide_event()

  def _update_state(self):
    super()._update_state()
    self.controller._update_state()

  def _render(self, rect):
    rl.draw_rectangle_rec(rect, rl.Color(15, 18, 22, 255))
    x, width = rect.x + 12, rect.width - 24
    current, target = self.controller.firmware_values()
    text_lines(f'{current} -> {target}', rl.Rectangle(x, rect.y + 10, width, 24), 20, max_lines=1)
    text_lines(self.controller.connection_text(), rl.Rectangle(x, rect.y + 37, width, 22), 18, max_lines=1)
    bar = rl.Rectangle(x, rect.y + 65, width, 67)
    rl.draw_rectangle_rounded(bar, .12, 8, rl.Color(45, 50, 60, 255))
    value = self.controller.progress_value()
    if value is not None:
      rl.draw_rectangle_rec(rl.Rectangle(bar.x + 2, bar.y + 2, (bar.width - 4) * max(0, min(100, value)) / 100, bar.height - 4),
                            self.controller.progress_color())
    text_lines(self.controller.progress_text(), rl.Rectangle(x + 8, bar.y + 8, width - 16, 52), 22, center=True)
    text_lines(self.controller.footer_text(), rl.Rectangle(x, rect.y + 140, width, 44), 18)
    y = rect.y + rect.height - 46
    self._back.render(rl.Rectangle(x, y, 86, 38))
    self._help.render(rl.Rectangle(x + 98, y, 86, 38))
    self._start.render(rl.Rectangle(x + 196, y, width - 196, 38))


class FirmwareNoticeMici:
  """Reuse monitor decisions; never starts USB work from a driving notice."""
  def __init__(self, clock=time.monotonic):
    self.clock, self.key, self.until = clock, None, 0.

  def render(self, rect, monitor, *, onroad, allowed=True):
    view = monitor.view if monitor is not None else None
    if not allowed or view is None or not view.enabled or view.onroad != onroad:
      return False
    post_update = view.update_phase in ('boot_unconfirmed', 'boot_mismatch', 'complete')
    if onroad:
      if view.state != 'recommended' and not post_update:
        self.key, self.until = None, 0.
        return False
      key = (view.bus, view.current, view.target, view.cycle, view.update_phase)
      if (view.onroad_due or post_update) and key != self.key:
        self.key, self.until = key, self.clock() + 8.
        if view.onroad_due:
          monitor.acknowledge('onroad')
      if key != self.key or self.clock() >= self.until:
        return False
      bounds = rl.Rectangle(rect.x + 8, rect.y + rect.height - 48, rect.width - 16, 44)
      size = 16
    else:
      if not view.offroad_due:
        return False
      bounds = rl.Rectangle(rect.x + 8, rect.y + 8, rect.width - 16, 164)
      size = 22
    rl.draw_rectangle_rounded(bounds, .12, 8, rl.Color(25, 35, 50, 245))
    title = {'complete': 'FPGA firmware identity confirmed onroad.',
             'boot_unconfirmed': 'Firmware reception not confirmed', 'boot_mismatch': 'Firmware identity mismatch'}.get(
               view.update_phase, 'FPGA firmware update available.')
    text_lines(tr(title), rl.Rectangle(bounds.x + 8, bounds.y + 3, bounds.width - 16, 52), size,
               rl.Color(255, 210, 100, 255), max_lines=1 if onroad else 2)
    hint = ('Update FPGA firmware from the Land Rover menu.' if view.update_phase != 'complete'
            else 'Reported firmware matches the bundled release.')
    text_lines(tr(hint), rl.Rectangle(bounds.x + 8, bounds.y + (24 if onroad else 62), bounds.width - 16, 52),
               size, max_lines=1 if onroad else 3)
    return True
