"""Startup failures must identify missing assets without replacing their content."""
import hashlib
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.ui.tests.pc_ui_smoke import AssetResolver


def asset(tmp_path):
  root, source = tmp_path/'root', tmp_path/'source'
  root.mkdir(); source.mkdir()
  data = b'known asset bytes'
  oid = hashlib.sha256(data).hexdigest()
  (root/'icon.png').write_text(f'version https://git-lfs.github.com/spec/v1\noid sha256:{oid}\nsize {len(data)}\n')
  return root, source, data


def test_verified_local_asset_resolves_without_rewriting_pointer(tmp_path):
  root, source, data = asset(tmp_path)
  before = (root/'icon.png').read_bytes()
  (source/'icon.png').write_bytes(data)
  resolver = AssetResolver(root, (source,), object_path=lambda _: tmp_path/'absent')
  assert resolver.resolve(root/'icon.png') == str(source/'icon.png')
  assert (root/'icon.png').read_bytes() == before


@pytest.mark.parametrize('data', (b'wrong asset bytes', b'x'))
def test_wrong_hash_or_size_never_replaces_missing_asset(tmp_path, data):
  root, source, _ = asset(tmp_path)
  (source/'icon.png').write_bytes(data)
  resolver = AssetResolver(root, (source,), object_path=lambda _: tmp_path/'absent')
  with pytest.raises(RuntimeError, match='unresolved LFS pointer'):
    resolver.resolve(root/'icon.png')


def test_asset_can_resolve_from_existing_object_cache(tmp_path):
  root, _, data = asset(tmp_path)
  cached = tmp_path/'cached'
  cached.write_bytes(data)
  resolver = AssetResolver(root, object_path=lambda _: cached)
  assert resolver.resolve(root/'icon.png') == str(cached)
  with pytest.raises(RuntimeError, match='Missing UI asset'):
    resolver.resolve(root/'missing.png')


def test_invalid_native_image_fails_before_resize_or_premultiply(monkeypatch):
  from openpilot.system.ui.lib import application
  monkeypatch.setattr(application.rl, 'load_image', lambda _: NS(width=0, height=0))
  monkeypatch.setattr(application.rl, 'image_alpha_premultiply', lambda _: pytest.fail('invalid image used'))
  with pytest.raises(RuntimeError, match='missing.png.*0x0.*LFS'):
    application.GuiApplication._load_image_from_path(None, 'missing.png', 100, 100, alpha_premultiply=True)
