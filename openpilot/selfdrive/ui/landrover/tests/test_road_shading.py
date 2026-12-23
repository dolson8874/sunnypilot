"""Backdrop coverage follows torque geometry without changing it or other cars."""
from types import SimpleNamespace as NS
import math

import numpy as np
import pytest
import raylib_nb as rl

from openpilot.selfdrive.ui.landrover import road_shading as shade
from openpilot.selfdrive.ui.mici.onroad import torque_bar as torque
from openpilot.selfdrive.ui.sunnypilot.onroad import augmented_road_view as road
from openpilot.selfdrive.ui.sunnypilot.onroad import hud_renderer as hud


@pytest.mark.parametrize('width',[500,1000,2080])
@pytest.mark.parametrize('bottom',[0,60])
def test_shade_bounds_cover_torque_geometry_without_advancing_filters(width,bottom):
  bar=object.__new__(torque.TorqueBar)
  bar._scale=3.0
  rect=rl.Rectangle(40,40,width,1000-bottom)
  bounds=bar.background_bounds(rect)
  for value in np.linspace(-1,1,21):
    height=np.interp(abs(value),[.5,1],[42,168])
    offset=np.interp(abs(value),[.5,1],[66,78])
    radius=3600
    for alpha in (0,.3,1):
      span=alpha*torque.TORQUE_ANGLE_SPAN*min(1,width/1428)
      for start,end in ((-90-span/2,-90+span/2),(-90,-90+span/2*value)):
        pts=torque.arc_bar_pts(radius+height/2,height,start,end,cap_radius=21)
        pts=pts+np.array([rect.x+rect.width/2,rect.y+rect.height+radius-offset])
        assert pts[:,0].min()>=bounds.x and pts[:,0].max()<=bounds.x+bounds.width
        assert pts[:,1].min()>=bounds.y and pts[:,1].max()<=bounds.y+bounds.height
  regions=shade.fade_regions((40,40,width,1000),(bounds.x,bounds.y,bounds.width,bounds.height),bottom)
  for i,a in enumerate(regions):
    for b in regions[i+1:]:
      assert min(a[0]+a[2],b[0]+b[2])<=max(a[0],b[0]) or min(a[1]+a[3],b[1]+b[3])<=max(a[1],b[1])
  if width==2080:
    assert sum(w*max(0,min(y+h,1040)-max(y,740)) for _,y,w,h in regions)<.6*width*300


@pytest.mark.parametrize('developer',[hud.DeveloperUiState.OFF,hud.DeveloperUiState.BOTTOM,hud.DeveloperUiState.BOTH])
def test_hud_keeps_existing_torque_rect(developer,monkeypatch):
  monkeypatch.setattr(hud,'ui_state',NS(developer_ui=developer))
  monkeypatch.setattr(hud,'get_bottom_dev_ui_offset',lambda:60)
  view=object.__new__(hud.HudRendererSP)
  rect=view.torque_rect(rl.Rectangle(40,40,2080,1000))
  assert (rect.x,rect.y,rect.width,rect.height)==(40,40,2080,1000-(60 if developer else 0))


@pytest.mark.parametrize('device,car,local',[('tici',road.CAR.LANDROVER_DEFENDER_2023,True),
                                        ('tizi',road.CAR.LANDROVER_DEFENDER_2023,False),
                                        ('mici',road.CAR.LANDROVER_DEFENDER_2023,False),('tici','other',False)])
def test_only_c3_defender_shading_changes(device,car,local,monkeypatch):
  trace=[]
  state=NS(torque_bar=True,status=road.UIStatus.ENGAGED,CP=NS(carFingerprint=car),developer_ui=road.DeveloperUiState.BOTTOM)
  monkeypatch.setattr(road,'ui_state',state)
  monkeypatch.setattr(road.HARDWARE,'get_device_type',lambda:device)
  monkeypatch.setattr(road,'get_bottom_dev_ui_offset',lambda:60)
  monkeypatch.setattr(road,'draw_local_fade',lambda *a:trace.append('local'))
  monkeypatch.setattr(rl,'draw_rectangle_gradient_v',lambda *a:trace.append('legacy'))
  view=object.__new__(road.AugmentedRoadViewSP)
  view._fade_alpha_filter=NS(update=lambda value:1)
  view._hud_renderer=NS(torque_background_bounds=lambda r:r)
  view.update_fade_out_bottom_overlay(rl.Rectangle(40,40,2080,1000))
  assert trace==(['local'] if local else ['legacy']*3)


def test_clipped_bands_valid_cached_and_no_overlapping_blends(monkeypatch):
  calls=[]
  monkeypatch.setattr(rl,'draw_rectangle_gradient_v',lambda *a:calls.append(a))
  monkeypatch.setattr(rl,'draw_rectangle_gradient_ex',lambda r,tl,bl,br,tr:calls.append((r.x,r.y,r.width,r.height,tl,bl)))
  rect=rl.Rectangle(40,40,2080,1000)
  bounds=rl.Rectangle(600,700,900,400)
  shade.draw_local_fade(rect,bounds,60,.75,road.FADE_BANDS,road.FADE_HEIGHT)
  assert calls
  assert all(w>0 and h>0 and x>=40 and y>=740 and x+w<=2120 and y+h<=1040 for x,y,w,h,*_ in calls)
  assert all(0<=color.a<=210 for row in calls for color in row[-2:])
  assert shade.fade_regions((0,0,0,0),(0,0,1,1),0)==()
  assert shade.fade_regions((0,0,100,100),(math.nan,0,1,1),0)==()
  assert shade.fade_regions.cache_info().maxsize==32
