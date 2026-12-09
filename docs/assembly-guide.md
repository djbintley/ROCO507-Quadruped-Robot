# R4 assembly and servo centring

The images below are CAD renders of the R4 parts and assembly. For one robot, print one chassis and four each of the hip, upper leg and lower leg. Assemble and wire one complete corner first to check the fit before repeating it.

![R4 chassis, one required](images/Chassis_x1.png)
![Hip, four required](images/Hip_x4.png)
![Upper leg, four required](images/Upper_x4.png)
![Lower leg, four required](images/Lower_x4.png)

## The assembly position

The pictures show **CAD zero** at all twelve joints. Each hip points radially outwards from its tray corner. The upper and lower leg are straight and point vertically down from the hip pitch axis. Support the tray while fitting the legs.

![All joints at the CAD zero assembly position](images/neutral_overview.png)

![The straight upper and lower links at CAD zero](images/zero_side.png)

The spline permits discrete horn positions. With the servo at its chosen centre signal, seat the horn at the closest spline tooth that lets the receiving fork sit at the pictured CAD-zero position. Record any remaining angular offset for that individual joint. Do not twist the shaft to align the fork. The precise servo pulse and the available travel in both directions must be checked on the actual servo.

## Hardware for one corner

- One hip, one upper leg, one lower leg and the associated chassis corner.
- Three MG996R servos, three matching metal horns and three 8 × 22 × 7 mm bearings.
- Twelve M3 × 10 mm button-head screws and twelve M3 nuts, plus the three spline-centre screws supplied for the servos. The design uses two diagonal flange fasteners and two horn fasteners per servo. Confirm that the horn holes accept M3, that the nut threads engage fully and that the two-flange attachment holds under load.

The journal is integrated into the stationary holder. The fork carries the outer bearing seat and the shaped horn pocket. A Ø8.05 mm journal, Ø11.20 mm shoulder and 3.50 mm horn-pocket depth were designed from the supplied references. Check the fit in the actual print and hardware.

## Centre the unloaded servos

1. With servo power disconnected, connect ESP32 GPIO 21 to PCA9685 SDA and GPIO 22 to SCL, and connect the logic grounds. The board address is `0x40`. Use the 3.3 V logic supply and an appropriately sized separate servo supply with a common ground. Connect servos with the signal, positive and ground wires matching the board markings.
2. During initial assembly, the unloaded servos were centred at **351 counts** (~1,720 µs at 49.82 Hz using the measured 27,750,400 Hz oscillator and prescale 135) with a separate bench centring sketch that is not included in this repository.
3. The R4 firmware provides the same 351-count centre one channel at a time: upload [R4_Arduino.ino](../firmware/R4_Arduino/R4_Arduino.ino), open Serial Monitor at 115200 baud (Newline), remove horns and mechanical load, connect servo power, send `EDIT`, and then send `SELECT <leg> <axis> <channel>` (for example `SELECT FL YAW 0`) to hold that single channel at 351 counts. Fit the horn while held, then send `OFF` before changing connections. See [commissioning.md](commissioning.md) for the full serial calibration sequence.
4. If the firmware reports a PCA I²C fault, disconnect servo power and check the wiring. A lost I²C connection can prevent the ESP32 from switching the PCA outputs off.

## Assemble one corner

1. Remove support material from the servo apertures, horn pockets, bearing entrances, keeper fingers, nut slots and cable exits. Check the bearings and horns fit by hand.
2. Install the yaw servo in its chassis pocket and the hip-pitch servo in the hip holder. Install the knee servo in the upper-leg holder. Each bearing journal is part of its holder. Fit the two captive nuts and diagonal M3 flange screws for each motor. Route the leads into their open channels as the servos are installed.
3. Centre each unloaded servo using the procedure above. Place its metal horn on the spline in the orientation that will seat in the **shaped recess on the inner fork face** when the receiving part is at CAD zero. The pocket has an arm-shaped seating floor and a hub clearance. Insert the servo's spline-centre screw through the access path and tighten it.
4. Slide the open end of the receiving fork over the horn and bare journal. The hip receives the chassis yaw joint, the upper leg receives the hip-pitch joint, and the lower leg receives the knee joint. Seat the horn arm against the pocket floor, then fit the two M3 horn screws. Do not spread the fork to force the parts together.
5. Insert the bearing axially from the outside of the fork past its keeper fingers. Press on the appropriate race, check that the fingers return, the journal shoulder contacts the inner race, and the outer race remains seated. Check each joint rotates freely by hand with servo power off.

![The upper-leg fork showing the two different sides of the interface](images/fork_views.png)

The upper pair shows opposite sides of the upper-leg fork. The open circular seat receives the bearing and the opposite inner face contains the horn pocket. Use the actual printed pocket and horn to establish the final spline orientation.

## Route the wires

- **Yaw lead** runs from its fixed chassis pocket through the side exit and along the chassis perimeter.
- **Hip-pitch lead** anchors to the hip, crosses yaw in a protected flex loop, then anchors to the chassis and joins the perimeter route.
- **Knee lead** runs along the upper leg, crosses hip pitch in a flex loop, follows the hip guide and crosses yaw alongside the pitch lead. The lower leg carries no lead.

Lay the plugs into the open-sided entries and leave smooth bends of at least 6 mm inside radius with the wires flat. Anchor both sides of each moving loop. The design estimates 341 mm from the knee servo to the local tray handoff, so the roughly 300 mm knee lead will need an extension. Fix the extension connection on a rigid span.

With the unpowered robot supported, gently move the wired leg through the intended poses. Check each loop remains untwisted, untensioned and clear of the horn, fastener heads, fork and bearing. Check the horn bolts, bearing retention and centre-screw access. Repeat the corner only after this dry assembly works.
