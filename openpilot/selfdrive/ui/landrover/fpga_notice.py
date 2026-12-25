"""Defender information-only notices; no vehicle or programming actions."""
import time

import raylib_nb as rl

from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.button import Button
from openpilot.system.ui.widgets.label import gui_label

UPDATE_GUIDANCE = 'Update FPGA firmware from Settings > Vehicle.'
RUNTIME_GUIDANCE = ('With the vehicle connected, select Settings > Device > Exit Always Offroad. '
                    'The running version is checked automatically while parked.')
CAN_GUIDANCE = 'Check the board power and vehicle CAN connection.'
STATE_LABELS = {
  'disabled': 'Firmware check disabled: select the connected CAN bus.',
  'waiting': 'Waiting for FPGA firmware identity.',
  'matching': 'The reported firmware identity matches the bundled release.',
  'recommended': 'FPGA firmware update available.',
  'stale': 'Identity reception expired; the last observation is retained.',
  'conflicting': 'Conflicting firmware identities: check the board and CAN bus.',
  'newer': 'A newer firmware version is reported; no downgrade is recommended.',
  'different': 'Different firmware build: compatibility needs confirmation.',
  'unavailable': 'Firmware status unavailable. Check the installed files and retry.',
}


def version_text(identity):
  return tr('Unknown') if identity is None else f'{identity.version} / build {identity.build_id}'


def firmware_details(view):
  if view is None or not view.enabled:
    return tr('Waiting for FPGA firmware identity.')
  current = version_text(view.current)
  menu = getattr(view, 'observation_mode', '') == 'menu'
  origin = (tr('CAN1 observation in settings') if getattr(view, 'identity_source', '') == 'menu' else
            tr('Drive-start observation') if view.onroad and view.check_state == 'complete' else
            tr('Last drive observation') if view.historical else tr('Received firmware'))
  age = tr('Previous session') if view.age is None else tr('{} s ago').format(int(view.age))
  check = {'complete': 'Drive-start check complete; CAN observation stopped.',
           'expired': 'Drive-start check timed out; retry on the next drive.',
           'checking': 'Checking firmware at drive start (up to 10 seconds).',
           'interrupted': 'Drive-start check was interrupted; retry on the next drive.'}.get(view.check_state)
  if menu:
    check = {'complete': 'Settings check complete; CAN observation stopped.',
             'checking': 'Checking CAN1 firmware in settings (up to 10 seconds).',
             'expired': 'No CAN1 identity received. Offroad power saving can stop CAN1 reception.'}.get(view.check_state)
  lines = [f'{origin}: {current} ({age})', tr('Bundled firmware: {}').format(version_text(view.target)),
           tr('CAN bus: {}').format(view.bus), tr(STATE_LABELS[view.state])]
  if check is not None:
    lines.append(tr(check))
  if view.update_phase in ('awaiting_onroad', 'boot_unconfirmed', 'boot_mismatch', 'complete'):
    lines.append(tr({
      'awaiting_onroad': ('Checking the reported running firmware version.' if view.onroad else RUNTIME_GUIDANCE),
      'boot_unconfirmed': CAN_GUIDANCE,
      'boot_mismatch': 'Received firmware differs from the file',
      'complete': 'Running firmware version confirmed',
    }[view.update_phase]))
  return '\n'.join(lines)


class OnroadFpgaNotice:
  def __init__(self, clock=time.monotonic):
    self.clock = clock
    self.key = None
    self.until = 0.

  def render(self, rect, monitor, *, allowed=True, right_debug=False):
    view = monitor.view if monitor is not None else None
    post_update = view is not None and view.update_phase in ('boot_unconfirmed', 'boot_mismatch', 'complete')
    stored = bool(view is not None and view.pending is not None
                  and view.state in ('waiting', 'stale'))
    recommended = view is not None and (view.state == 'recommended' or stored)
    if view is None or not view.enabled or not view.onroad or (not recommended and not post_update):
      self.key, self.until = None, 0.
      return
    now = self.clock()
    key = (view.bus, view.current, view.target, view.cycle, view.update_phase)
    if allowed and key != self.key:
      self.key = key
      self.until = now + 8. if view.onroad_due or post_update else 0.
      if view.onroad_due:
        monitor.acknowledge('onroad')
    if not allowed or key != self.key:
      return
    if recommended and (now >= self.until or right_debug):
      # The checked drive-start result remains pending without additional CAN
      # polling. Reserve the existing right debug column instead of hiding it.
      reserve = 252. if right_debug else 24.
      width = min(620., rect.width - reserve - 24.)
      if width < 440.:
        return
      y = rect.y + (340. if right_debug and rect.width < 2000. else 24.)
      bounds = rl.Rectangle(rect.x + rect.width - reserve - width, y, width, 116.)
      rl.draw_rectangle_rounded(bounds, .1, 8, rl.Color(30, 40, 55, 230))
      gui_label(rl.Rectangle(bounds.x + 16, bounds.y + 10, bounds.width - 32, 52),
                tr('FPGA update reminder' if stored else 'FPGA update needed'), 42,
                rl.Color(255, 210, 100, 255), font_weight=FontWeight.BOLD)
      gui_label(rl.Rectangle(bounds.x + 16, bounds.y + 64, bounds.width - 32, 42),
                tr('Vehicle > FPGA (Offroad)'), 34)
      return
    if now >= self.until or right_debug:
      return
    bounds = rl.Rectangle(rect.x + rect.width - 964., rect.y + 24., 940., 184.)
    rl.draw_rectangle_rounded(bounds, .1, 8, rl.Color(30, 40, 55, 230))
    title = {'complete': 'Running firmware version confirmed',
             'boot_unconfirmed': 'FPGA firmware not received', 'boot_mismatch': 'Received firmware differs from the file'}.get(
               view.update_phase, 'Stored FPGA update reminder' if stored else 'FPGA firmware update available.')
    gui_label(rl.Rectangle(bounds.x + 20., bounds.y + 12., bounds.width - 40., 54.),
              tr(title), 42, rl.Color(255, 210, 100, 255), font_weight=FontWeight.BOLD)
    versions = f'{version_text(view.pending if stored else view.current)} -> {version_text(view.target)}'
    gui_label(rl.Rectangle(bounds.x + 20., bounds.y + 70., bounds.width - 40., 48.),
              versions if stored else tr('Drive-start check') + ': ' + versions, 36)
    hint = 'Check the board/CAN connection; retry confirmation on the next drive.' if view.update_phase == 'boot_unconfirmed' else UPDATE_GUIDANCE
    if view.update_phase == 'complete':
      hint = 'Reported firmware matches the bundled release.'
    gui_label(rl.Rectangle(bounds.x + 20., bounds.y + 122., bounds.width - 40., 48.), tr(hint), 36)


class OffroadFpgaNotice(Widget):
  def __init__(self):
    super().__init__()
    self.monitor = None
    self._open_settings = None
    self._view = Button(lambda: tr('View'), click_callback=self._open, font_size=44)
    self._later = Button(lambda: tr('Later'), click_callback=self._dismiss, font_size=44)

  def render_if_needed(self, rect, monitor):
    if monitor is None or not monitor.view.enabled or not monitor.view.offroad_due or monitor.view.onroad:
      return False
    self.monitor = monitor
    self.render(rect)
    return True

  def _dismiss(self):
    if self.monitor is not None:
      self.monitor.acknowledge('offroad')

  def set_open_callback(self, callback):
    self._open_settings = callback

  def _open(self):
    if self._open_settings is not None:
      self._dismiss()
      self._open_settings()

  def _render(self, rect):
    view = self.monitor.view
    rl.draw_rectangle_rounded(rect, .04, 8, rl.Color(40, 45, 55, 255))
    x, width = rect.x + 40., rect.width - 80.
    gui_label(rl.Rectangle(x, rect.y + 45., width, 80.), tr('FPGA firmware update available.'), 54, font_weight=FontWeight.BOLD)
    font = gui_app.font(FontWeight.NORMAL)
    text = '\n'.join((tr('Last drive observation') + ': ' + version_text(view.pending),
                      tr('Bundled firmware: {}').format(version_text(view.target)),
                      tr('Update completion has not been confirmed.'), tr(UPDATE_GUIDANCE)))
    wrapped = '\n'.join(line for part in text.splitlines() for line in wrap_text(font, part, 46, int(width)))
    text_size = measure_text_cached(font, wrapped, 46)
    rl.draw_text_ex(font, wrapped, rl.Vector2(x, rect.y + 170.), 46, 0, rl.WHITE)
    y = max(rect.y + rect.height - 140., rect.y + 200. + text_size.y)
    button_width = (width - 24.) / 2
    self._view.render(rl.Rectangle(x, y, button_width, 100.))
    self._later.render(rl.Rectangle(x + button_width + 24., y, button_width, 100.))


def connect_fpga_notice(home, settings, open_settings):
  """Reuse the existing settings navigation; never construct a second updater."""
  from openpilot.selfdrive.ui.landrover.features import FEATURES
  if not FEATURES.fpga_info:
    return
  panel_type = next((key for name in ('VEHICLE', 'LANDROVER') for key in settings._panels
                     if key.name == name and callable(getattr(settings._panels[key].instance, 'focus_fpga', None))), None)
  if panel_type is None:
    return
  def open_inline():
    open_settings(panel_type)
    settings._panels[panel_type].instance.focus_fpga()
  home._fpga_notice.set_open_callback(open_inline)
