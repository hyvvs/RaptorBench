# When no local route remains

During an automatic hand launch or runway mission, Raptor Bench can end the survey early and ask PX4 to fly the reviewed landing sequence. The request happens once. The survey stays closed even if the camera sees the bird again. In Pilot mode the pilot handles recovery.

## What triggers the request

The planner reports `NoLocalRoute` when it runs out of eligible paths. For example, a scan might support only the rear sectors while the aircraft needs to turn or continue forward. The [survey driver](integrated_session.py) logs the rejected sweep, checks for newer information and transmits no guidance for that sweep.

The [automatic session](runway_session.py) can request Return from the verified mission hold or after the survey mode is confirmed by both MAVLink and the external mode bridge. It cannot issue this request during a mode change. The existing first-hold skip for a completely unsupported, contact-free scan remains separate.

## What can block recovery

The [recovery checks](route_recovery.py) rely on the independently surveyed recovery volume required by the [field](FIELD_PLAN.md) or [runway](RUNWAY_PLAN.md) profile. A partial scan alone cannot establish clearance. The checks can reject Return for any of the following reasons.

- No supported sectors during active survey, or any measured horizontal contact within the configured scanner range, even above or below the flight band.
- A retained obstacle or projected moving contact intersects the turn reserve, the direct corridor to the approach orbit or the corridor from the orbit to touchdown. This planar screen treats conflicting heights conservatively.
- A recent lost position still constrains the planner, vision is uncertain, bird motion is unresolved or a tracked bird could enter the protected corridor under either of the short-term motion estimates.
- The aircraft lacks the required fence or altitude reserve, moves outside the checked margins, or the checked scan or track changes or expires before transmission.
- Pilot takeover, Stop, a stale bridge, failed health checks, a changed mission or a pending command. The [PX4 link](runway_link.py) performs its normal final checks before sending the single Return request.

If recovery is vetoed or PX4 rejects the request, guidance ends and the operator must verify independent control. Raptor Bench neither retries the command nor resumes survey guidance. PX4 controls the flight after handover. The companion no longer steers around new obstacles or maintains bird separation during Return. The geometric checks cannot predict the actual wind, turn, climb or landing path.

## How to verify a run

Look in `guidance.jsonl` for the rejected sweep, then `RETURN REQUESTED` with reason `No local route during survey` or `No local route at hold`. Check for `RETURN CONFIRMED` and `LANDED AND DISARMED` separately. A request alone cannot establish that the aircraft landed. If no request was sent, check the final status for a veto or input fault.

Run `python -m unittest test_route_recovery` from the app directory on Linux. These tests use scripted MAVLink packets and a local mode socket. They exercise both automatic profiles, blocked returns, lost sightings, overrides and a denied request. They do not measure sensor reliability or flight performance.
