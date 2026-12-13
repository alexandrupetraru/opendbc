from dataclasses import dataclass as _dataclass, field, is_dataclass
from enum import Enum, StrEnum as _StrEnum, auto
from typing import dataclass_transform, get_origin

import os
import capnp
from opendbc.car.common.basedir import BASEDIR

capnp.remove_import_hook()
car = capnp.load(os.path.join(BASEDIR, "car.capnp"), imports=[BASEDIR])

CarState = car.CarState
RadarData = car.RadarData
CarControl = car.CarControl
CarParams = car.CarParams

CarStateT = capnp.lib.capnp._StructModule
RadarDataT = capnp.lib.capnp._StructModule
CarControlT = capnp.lib.capnp._StructModule
CarParamsT = capnp.lib.capnp._StructModule

# sunnypilot structs

AUTO_OBJ = object()


def auto_field():
  return AUTO_OBJ


@dataclass_transform()
def auto_dataclass(cls=None, /, **kwargs):
  cls_annotations = cls.__dict__.get('__annotations__', {})
  for name, typ in cls_annotations.items():
    current_value = getattr(cls, name)
    if current_value is AUTO_OBJ:
      origin_typ = get_origin(typ) or typ
      if isinstance(origin_typ, str):
        raise TypeError(f"Forward references are not supported for auto_field: '{origin_typ}'. Use a default_factory with lambda instead.")
      elif origin_typ in (int, float, str, bytes, list, tuple, bool) or is_dataclass(origin_typ):
        setattr(cls, name, field(default_factory=origin_typ))
      elif issubclass(origin_typ, Enum):  # first enum is the default
        setattr(cls, name, field(default=next(iter(origin_typ))))
      else:
        raise TypeError(f"Unsupported type for auto_field: {origin_typ}")

  # TODO: use slots, this prevents accidentally setting attributes that don't exist
  return _dataclass(cls, **kwargs)


class StrEnum(_StrEnum):
  @staticmethod
  def _generate_next_value_(name, start, count, last_values):
    # auto() defaults to name.lower()
    return name


@auto_dataclass
class CarParamsSP:
  flags: int = auto_field()        # flags for car specific quirks
  safetyParam: int = auto_field()  # flags for custom safety flags
  pcmCruiseSpeed: bool = auto_field()
  intelligentCruiseButtonManagementAvailable: bool = auto_field()
  enableGasInterceptor: bool = auto_field()

  neuralNetworkLateralControl: 'CarParamsSP.NeuralNetworkLateralControl' = field(default_factory=lambda: CarParamsSP.NeuralNetworkLateralControl())

  @auto_dataclass
  class NeuralNetworkLateralControl:
    model: 'CarParamsSP.NeuralNetworkLateralControl.Model' = field(default_factory=lambda: CarParamsSP.NeuralNetworkLateralControl.Model())
    fuzzyFingerprint: bool = auto_field()

    @auto_dataclass
    class Model:
      path: str = auto_field()
      name: str = auto_field()


@auto_dataclass
class ModularAssistiveDrivingSystem:
  state: 'ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState' = field(
    default_factory=lambda: ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState.disabled
  )
  enabled: bool = auto_field()
  active: bool = auto_field()
  available: bool = auto_field()

  class ModularAssistiveDrivingSystemState(StrEnum):
    disabled = auto()
    paused = auto()
    enabled = auto()
    softDisabling = auto()
    overriding = auto()


@auto_dataclass
class IntelligentCruiseButtonManagement:
  state: 'IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState' = field(
    default_factory=lambda: IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState.inactive
  )
  sendButton: 'IntelligentCruiseButtonManagement.SendButtonState' = field(
    default_factory=lambda: IntelligentCruiseButtonManagement.SendButtonState.none
  )
  vTarget: float = auto_field()

  class IntelligentCruiseButtonManagementState(StrEnum):
    inactive = auto()
    preActive = auto()
    increasing = auto()
    decreasing = auto()
    holding = auto()

  class SendButtonState(StrEnum):
    none = auto()
    increase = auto()
    decrease = auto()
    increaseCoarse = auto()  # SCC-L fast steps: increase, 10 km/h steps allowed where they land at or short of vTarget
    decreaseCoarse = auto()  # SCC-L fast steps: decrease, the same


@auto_dataclass
class LeadData:
  dRel: float = auto_field()
  yRel: float = auto_field()
  vRel: float = auto_field()
  aRel: float = auto_field()
  vLead: float = auto_field()
  dPath: float = auto_field()
  vLat: float = auto_field()
  vLeadK: float = auto_field()
  aLeadK: float = auto_field()
  fcw: bool = auto_field()
  status: bool = auto_field()
  aLeadTau: float = auto_field()
  modelProb: float = auto_field()
  radar: bool = auto_field()
  radarTrackId: int = auto_field()

  aLeadDEPRECATED: float = auto_field()


@auto_dataclass
class CarControlSP:
  mads: 'ModularAssistiveDrivingSystem' = field(default_factory=lambda: ModularAssistiveDrivingSystem())
  params: list['CarControlSP.Param'] = auto_field()
  leadOne: 'LeadData' = field(default_factory=lambda: LeadData())
  leadTwo: 'LeadData' = field(default_factory=lambda: LeadData())
  intelligentCruiseButtonManagement: 'IntelligentCruiseButtonManagement' = field(default_factory=lambda: IntelligentCruiseButtonManagement())

  @auto_dataclass
  class Param:
    key: str = auto_field()
    value: bytes = auto_field()
    type: 'CarControlSP.ParamType' = field(
      default_factory=lambda: CarControlSP.ParamType.string
    )

  class ParamType(StrEnum):
    string = auto()
    bool = auto()
    int = auto()
    float = auto()
    time = auto()
    json = auto()
    bytes = auto()


@auto_dataclass
class CarStateIC:
  steeringCurvature: float = auto_field()
  steeringSlightlyPressed: bool = auto_field()
  steerFaultWarning: bool = auto_field()
  radarDisableFailed: bool = auto_field()
  batteryDetails: 'CarStateIC.BatteryDetails' = field(default_factory=lambda: CarStateIC.BatteryDetails())
  cruiseSpeedLimit: float = auto_field()
  cruiseSpeedLimitPredicative: float = auto_field()
  cruiseSpeedLimitPredicativeType: int = auto_field()
  # the car's own Lane Assist: active (it may steer), and steering now (reacting to a line)
  stockLaneAssistActive: bool = auto_field()
  stockLaneAssistIntervening: bool = auto_field()

  @auto_dataclass
  class BatteryDetails:
    capacity: float = auto_field()
    charge: float = auto_field()
    soc: float = auto_field()
    temperature: float = auto_field()
    heaterActive: bool = auto_field()
    voltage: float = auto_field()
    current: float = auto_field()
    power: float = auto_field()


@auto_dataclass
class CarControlIC:
  curvatureControllerActive: bool = auto_field()
  rollCompensation: float = auto_field()
  steerLimited: bool = auto_field()
  forceRHDForBSM: bool = auto_field()
  longComfortMode: bool = auto_field()
  disableCarSteerAlerts: bool = auto_field()
  cruiseSpeedLimit: bool = auto_field()
  cruiseSpeedLimitPredicative: bool = auto_field()
  cruiseSpeedLimitPredReactToSL: bool = auto_field()
  cruiseSpeedLimitPredReactToCurves: bool = auto_field()
  hudLeadFollowTime: float = auto_field()
  hudLeadDistance: float = auto_field()


@auto_dataclass
class CarParamsIC:
  dashcamOnlyReason: 'CarParamsIC.DashcamOnlyReason' = field(
    default_factory=lambda: CarParamsIC.DashcamOnlyReason.unknown
  )

  class DashcamOnlyReason(StrEnum):
    unknown = auto()
    radarDisableEngineOn = auto()


@auto_dataclass
class CarStateSP:
  speedLimit: float = auto_field()
  speedLimitAhead: float = auto_field()          # m/s, the most demanding lower limit on the route ahead, 0 for none
  speedLimitAheadDistance: float = auto_field()  # m to it
  # the car's map (VW PSD) on its most likely route: bend segments ahead as (start, end) pairs, curvature linear between
  routeAheadValid: bool = auto_field()
  routeCurvatureDist: list[float] = auto_field()  # m
  routeCurvature: list[float] = auto_field()      # 1/m, signed (left > 0)
  streetType: int = auto_field()                  # current road: 0 unknown, 1 inside a built-up area, 2 outside, 3 motorway
  rearFogLight: bool = auto_field()               # the rear fog light is on (only used in thick fog)
  wipersActive: bool = auto_field()               # the front wipers are wiping (rain)
  radarLeadAvailable: bool = auto_field()         # the radar's own lead reaches openpilot (VW MQB Evo Gen 2: ACC_19)
