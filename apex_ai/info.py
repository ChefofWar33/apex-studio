"""Shared Info-tab text and user guide, written using ASD-STE100 guidance.

Domain nouns in the Terms section and exact interface labels are technical names.
The standard is a writing reference, not a certification claim.
"""
import re

WRITING_REFERENCE = 'https://www.asd-ste100.org/assets/files/ASD-STE100_ISSUE9.pdf'

TEXT = '''1. Purpose

Apex Studio controls a vehicle in Forza Horizon 6.

The app receives telemetry from the game. Telemetry contains vehicle measurements, control inputs, and race information.

The app uses a reference lap to calculate the required path and speed.

The app sends steering, throttle, brake, and gear commands through a virtual controller.

2. Terms

- Reference lap: A recorded lap that supplies the source path, speed, and vehicle data.
- Racing line: The path that the app tells the vehicle to follow.
- Target speed: The speed that the app requests at a track position.
- Telemetry frame: One set of vehicle measurements from the game.
- Line error: The distance between the vehicle and the required racing line.
- Speed error: The actual speed minus the target speed.
- Mini-sector: A short track section that the app uses for measurements and speed trials.
- Session: The recorded data from one automatic driving run.

3. Steering control

The app compares the vehicle position with the racing line.

The app also measures the vehicle heading, rotation, and lateral tyre slip. Lateral tyre slip indicates sideways tyre movement.

The steering controller calculates the rotation necessary to follow the line.

The controller checks the vehicle response on each telemetry frame. It adjusts steering when the measured rotation differs from the required rotation.

The controller also checks the line ahead. This check helps the vehicle prepare for a change in direction.

The controller can use opposite steering to control excessive rotation.

4. Speed control

The reference lap supplies the starting speed at each track position.

The speed planner examines the track ahead. It calculates the braking necessary to reach the next speed targets.

The planner uses a rolling forecast. The forecast normally covers approximately three seconds and extends for stopping distance.

The forecast distance cannot exceed 330 metres.

During normal driving, the app aims approximately 50 milliseconds ahead along the speed curve.

This speed lead starts acceleration earlier when the reference speed increases. It starts deceleration earlier when the reference speed decreases.

The speed lead does not change the saved reference lap or its recorded positions.

5. Throttle and brake control

The app compares the target speed with the actual speed.

The throttle controller also considers the acceleration necessary to follow the speed curve.

The brake controller compares the required deceleration with the measured deceleration.

The app matches measured pedal inputs with the acceleration or deceleration from the same response period.

The app can request full throttle or full brake when necessary.

The current control system does not use a pedal ramp.

When the game's ABS option is ON, the game controls wheel lock.

6. Traction control and understeer relief

The traction controller checks longitudinal wheel slip. This slip occurs when a driven wheel turns too fast for the vehicle speed.

The app calculates this slip from wheel rotation speed, rolling radius, and vehicle speed.

The normal driven-wheel slip target is 15%.

The app checks the driven wheels for the current drivetrain:
- Front-wheel drive uses the front wheels.
- Rear-wheel drive uses the rear wheels.
- All-wheel drive uses all four wheels.

The traction controller reduces throttle when driven-wheel slip is excessive. It restores throttle as the measured slip permits.

A separate control checks lateral tyre slip.

Understeer relief reduces throttle when average front lateral slip exceeds its limit and average rear lateral slip stays below its limit.

This condition helps distinguish front-tyre understeer from a slide that also involves the rear tyres.

The app can restore throttle as front lateral slip decreases.

7. Gear control

The app uses gear-change evidence from the reference lap for the vehicle.

It uses the recorded upshift positions to establish gear speed ranges.

During automatic driving, the app selects gears from those ranges.

Automatic driving laps do not change the reference gear ranges.

8. Pedal correction learning

Pedal correction learning helps the vehicle follow the requested speeds.

This learning operates when speed trials are OFF and pedal correction learning is ON.

The app compares speed, acceleration, deceleration, and pedal inputs at matching track positions.

A clean, completed lap can change the throttle and brake corrections.

The app excludes unreliable observations. These observations include manual intervention, resets, traction cuts, understeer relief, and gear changes.

The app limits the correction size. It also limits the change from one accepted pass.

New corrections take effect at the start/finish boundary.

Turning pedal correction learning OFF stops new learning. The app retains the corrections already stored.

This function does not learn a grip curve or train a neural network.

9. Speed trials

Speed trials test different speed percentages in individual mini-sectors.

When Speed trials is OFF, the app uses the unadjusted reference speeds as its starting curve.

The app retains the saved trial settings and timing memories.

When Speed trials is ON, the app uses the speed slider and saved mini-sector settings.

The speed slider range is -20% to +40%. The slider uses 0.1% steps.

The app can test many mini-sectors during one lap.

The app compares the approach, the mini-sector, and its exit. It also checks the following mini-sector and larger timing combinations.

The timing comparison uses a 25-millisecond loss tolerance.

The app stores:
- The fastest mini-sector passes.
- The mini-sector combinations that produced the fastest full sectors.
- The sector combinations that produced the fastest complete lap.

A faster, clean lap can supply a new speed baseline. This change does not replace the reference racing line.

10. Collisions and trial recovery

A detected collision invalidates the complete lap as a clean lap.

The collision mini-sector cannot earn a faster timing reward. The directly affected approach and exit also require clean evidence.

Other clean parts of the completed lap can still supply useful timing data.

A collision causes a local speed reduction. Repeated collisions cause a larger reduction.

Saved timing combinations cannot override the collision limit.

A faster neighboring setting cannot override the limit through interpolation.

The affected mini-sector requires three clean passes before a small upward speed retry.

The map information shows the recovery condition and clean-pass count.

11. Track maps

The Drive page contains the live map and lap history.

The maps show the reference path, adjusted path, recorded vehicle path, and vehicle position.

The line controls select the visible paths. The colour controls select the measurement shown on a path.

The maps divide the circuit into three main sectors and several mini-sectors.

Move the pointer over a mini-sector to see its measurements.

Select a mini-sector to examine that section at a larger scale.

The map information includes speed, acceleration, deceleration, lateral acceleration, and line error.

A positive speed error means the vehicle is above target. A negative speed error means the vehicle is below target.

The learning information also shows average absolute speed error. Opposite errors do not cancel in this average.

12. Sector colours

Purple identifies the fastest valid stored time for that vehicle and track.

Green indicates a gain against the current session comparison.

Yellow indicates a loss against that comparison.

Invalid laps can still show measurements and sector colours. These displays do not make the lap a valid clean record.

13. Racing line adjustments

Racing line adjustments change the path associated with a reference lap.

Mini-sector adjustments move the path inward or outward. Shared boundary adjustments change the path where two mini-sectors meet.

The maximum adjustment is three metres in either direction.

The smooth function calculates path adjustments within the available adjustment controls.

Automatic racing line adjustment can change the path after a collision or checkpoint miss.

The app saves path adjustments for the reference lap. Other vehicles that use that reference lap use those adjustments.

Lock racing line prevents path adjustments.

Deleting all racing line adjustments restores the original path. This action also clears the associated automatic adjustments.

14. Lap history and replay

Lap history shows recorded laps and their times.

The comparison map shows a selected lap with its reference lap.

Replay shows the vehicle positions, steering, throttle, brake, speed, gear, and tyre slip.

The replay controls start, pause, and stop playback.

The replay slider selects a position in the lap.

A selected mini-sector can repeat during replay. The replay speed controls permit slower playback.

When replay is paused, the left and right arrow keys move one frame at a time.

15. Vehicles, tracks, and saved data

The Vehicles page shows vehicle information, recorded evidence, and named saves.

Car ID, performance index, and drivetrain identify the vehicle configuration.

Pedal corrections also depend on the reference lap and racing line.

The Tracks page groups reference laps and automatic driving laps by track.

The app can identify a known track from its start/finish position. It can then select the reference lap last used for that track.

The Import / Export page contains telemetry-log and vehicle-data transfer functions.

At the start of a driving session, the app keeps the five most recent completed sessions.

The app deletes older unsaved session history and its associated automatic driving recordings.

Automatic cleanup preserves reference laps, track setup, calibration, and named saves.

16. Default keys

- F6: Start or stop steering calibration.
- F7: Show or hide the map overlay.
- F8: Start or stop automatic driving.
- F9: Start or stop reference-lap recording.

The app receives telemetry without automatic driving.

When you engage Apex, the app requests the game window and checks the race condition.

The app can send menu commands to resume a paused race. It waits for active race telemetry before driving.

Steering, throttle, or brake input can return control to the user.

Controller menu buttons do not cancel automatic driving.
'''


def sections():
    matches=list(re.finditer(r'(?m)^\d+\. (.+)$',TEXT))
    return tuple((match.group(0),TEXT[match.end():matches[i+1].start() if i+1<len(matches) else len(TEXT)].strip())
                 for i,match in enumerate(matches))


def markdown():
    return ('# Apex Studio — App information\n\n'
            'Writing reference: [ASD-STE100 Issue 9]('+WRITING_REFERENCE+').\n\n'
            +''.join('## '+title+'\n\n'+body+'\n\n' for title,body in sections()))
