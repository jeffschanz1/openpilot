"""
Ram 1500 (DT) passive longitudinal shadow.

v0 computes what a cruise-button based traffic cap and early coast would do and
logs it on longitudinalPlanSP.ramShadow. It sends nothing to the car: the modules
in this package have no access to CAN, the planner's target arbitration, ICBM, or
carControl. See shadow.py for the single integration point.

Personal fork of sunnypilot. sunnypilot's own code is licensed under the terms in
LICENSE.md (custom MIT, Haibin Wen, SUNNYPILOT LLC); this package follows the same
terms for the parts that derive from it.
"""
