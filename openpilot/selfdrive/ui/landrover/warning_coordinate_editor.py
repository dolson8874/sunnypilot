"""Local draft entry only. This editor cannot submit a vehicle request."""
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import DialogResult
from openpilot.system.ui.widgets.keyboard import Keyboard
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog


def open_coordinate_editor(menu):
  if not menu.selection_enabled() or menu.mode != menu.COORDINATE:
    return
  keyboard = Keyboard(max_text_size=96, min_text_size=9)
  keyboard.set_title(tr('0x31 mod1/2 coordinate trial'), tr('mod start-bit bit-count M/I raw-value OR/SET (example: 1 69 1 M 1 OR)'))
  value = menu.coordinate_trial
  operation = 'OR' if menu.coordinate_operation == 'OR' else 'SET'
  keyboard.set_text(f'{value.selector} {value.start_bit} {value.size} {"I" if value.byte_order == "intel" else "M"} {hex(value.value)} {operation}'
                    if value else '1 69 1 M 1 OR')

  def accept(result):
    if result != DialogResult.CONFIRM or menu.mode != menu.COORDINATE or not menu.selection_enabled():
      return
    if not menu.configure_coordinates(keyboard.text):
      gui_app.push_widget(ConfirmDialog(tr('Use one payload byte and OR or SET. CRC, counters, framing and existing warning bits are protected. The previous draft is unchanged.'), tr('OK')))
  keyboard.set_callback(accept)
  gui_app.push_widget(keyboard)


def open_sweep_editor(menu):
  if not menu.selection_enabled() or menu.mode != menu.SWEEP:
    return
  keyboard = Keyboard(max_text_size=96, min_text_size=9)
  keyboard.set_title(tr('Automatic one-byte value trial'), tr('mod byte first last step (example: 1 0 0x00 0xFF 1)'))
  value = menu.sweep_plan
  keyboard.set_text(f'{value.selector} {value.payload_index} {hex(value.first)} {hex(value.last)} {value.step}'
                    if value else '1 0 0x00 0xFF 1')

  def accept(result):
    if result != DialogResult.CONFIRM or menu.mode != menu.SWEEP or not menu.selection_enabled():
      return
    if not menu.configure_sweep(keyboard.text):
      gui_app.push_widget(ConfirmDialog(tr('Invalid byte range or no permitted values. The previous draft is unchanged.'), tr('OK')))
  keyboard.set_callback(accept)
  gui_app.push_widget(keyboard)
