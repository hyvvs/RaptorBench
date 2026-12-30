"""Passive final-approach observations for the hand-launch field profile.

Reads already received MAVLink records. It never requests telemetry or changes
flight mode. The alert is latched even if the final fix is inside the patch.
"""
import math

from pymavlink.dialects.v20 import common as c

if __package__:
    from .field_plan import _along_right
    from .survey_map import _plane
else:
    from field_plan import _along_right
    from survey_map import _plane


class ApproachWatch:
    def __init__(self):
        self.samples = 0
        self.peak = None
        self.alert = None
        self._last = None
        self.past_target = None

    def observe(self, pilot, now):
        """Return the first deviation once. Missing optional evidence abstains."""
        try:
            if not (pilot.hand and pilot.returning and pilot.pending is None
                    and not pilot.disarmed and pilot.phase=="RECOVERY"):
                return None
            def record(name, max_age):
                received, counter, value = pilot.link.seen[name]
                if counter<=pilot.recovery_counter or not 0<=now-received<=max_age:
                    return None
                return value
            mission = record("MISSION_CURRENT",2.5)
            gps = record("GLOBAL_POSITION_INT",.5)
            status = record("EXTENDED_SYS_STATE",2.5)
            if (mission is None or mission.seq!=4 or gps is None or status is None
                    or status.landed_state not in (c.MAV_LANDED_STATE_IN_AIR,c.MAV_LANDED_STATE_LANDING)
                    or self._last==gps.time_boot_ms):
                return None
            plan,site = pilot.plan,pilot.site
            height = gps.alt/1000
            limit = site.approach_width_m/2-plan.margin_m
            # LAND can be selected before the flight has left the orbit.
            # Wait for descent below the acceptance band. Continue through
            # flare even when instantaneous vertical speed reaches zero.
            tolerance = max(site.height_error_m,pilot.params.get("NAV_FW_ALTL_RAD",0.))
            if (not math.isfinite(height) or not 0<limit<math.inf
                    or height>=plan.approach[2]-tolerance):
                return None
            along,cross = _along_right(_plane(plan.land[:2]),(gps.lat/1e7,gps.lon/1e7),
                                       math.radians(plan.approach_deg))
            if not -plan.approach_m<=along<=site.patch_after_m or not math.isfinite(cross):
                return None
            self._last = gps.time_boot_ms
            self.samples += 1
            self.peak = max(self.peak or 0.,abs(cross))
            # The landed flag can lag contact through part of a slide.
            # Flag the first late sample for review without labelling it
            # ground contact or using it to issue a recovery command.
            if self.past_target is None and along>site.scatter_m:
                self.past_target=dict(boot_ms=gps.time_boot_ms,along_track_m=along,
                                      height_over_site_m=height-site.landing_height_m,
                                      allowed_radius_m=site.scatter_m)
            if abs(cross)>=limit and self.alert is None:
                self.alert = dict(boot_ms=gps.time_boot_ms,height_amsl_m=height,along_track_m=along,
                                  cross_track_m=cross,limit_m=limit)
                return self.alert.copy()
        except (AttributeError,KeyError,ValueError,TypeError,ArithmeticError,IndexError):
            # The primary landing monitor independently checks required
            # telemetry. Never end its work for an unavailable observation.
            return None
        return None

    def summary(self):
        outcome = "deviation" if self.alert else "sampled" if self.samples else "unobserved"
        return dict(status=outcome,samples=self.samples,peak_abs_cross_track_m=self.peak,
                    past_target_before_ground_report=self.past_target,touchdown_verified=False)

    def message(self, normal, *, finished=False):
        if self.past_target:
            normal+=" Review touchdown. Passed the target radius before a ground report."
        elif finished:
            normal+=" Touchdown location unverified."
        if self.alert:
            return (f"APPROACH DEVIATION · Peak cross-track {self.peak:.1f} m, "
                    f"limit {self.alert['limit_m']:.1f} m. "+normal)
        if finished:
            return normal+(" Final approach sampled only." if self.samples else
                           " Final approach unobserved.")
        return normal
