// Copyright (c) 2026 Autonomous Vehicle Systems Lab, University of Colorado at Boulder
// SPDX-License-Identifier: ISC

// Both SWIG modules can supply the VizSettings proxy. Keep absolute scales on the wire.
%pythoncode %{
from ctypes import c_float as _display_float
from math import isfinite as _isfinite
from numbers import Real as _Real


def _valid_display_scale(scale):
    # Match Vizard's ModelSize.Resolve without rounding the stored double.
    value = _display_float(scale).value
    return value > 0 and _isfinite(value)


def _size_factor_property(field, factory_scale):
    def get_factor(settings):
        scale = getattr(settings, field)
        return scale / factory_scale if _valid_display_scale(scale) else None

    def set_factor(settings, factor):
        if factor is None:
            setattr(settings, field, -1.0)
            return
        if isinstance(factor, bool) or not isinstance(factor, _Real):
            raise ValueError("Expected a positive finite size factor or None.")
        try:
            scale = float(factor) * factory_scale
        except OverflowError as error:
            raise ValueError("Size factor is too large for Vizard.") from error
        if not _valid_display_scale(scale):
            raise ValueError("Expected a positive finite size factor within Vizard's display range.")
        setattr(settings, field, scale)

    return property(get_factor, set_factor, doc="Size relative to the factory default. None uses the saved preference.")


VizSettings.spacecraftPlanetViewSizeFactor = _size_factor_property("spacecraftSizeMultiplier", 5.0)
VizSettings.spacecraftHelioViewSizeFactor = _size_factor_property("spacecraftHelioViewSizeMultiplier", 5.0)
VizSettings.celestialBodyHelioViewSizeFactor = _size_factor_property("celestialBodyHelioViewSizeMultiplier", 10.0)
%}
