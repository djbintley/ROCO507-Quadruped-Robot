# R4 stretch-on TPU grip sock

One [sock STL](R4_Grip_Sock.stl) fits any of the four identical R4 lower legs. The rounded cuff stretches over the ball and closes above its widest point. A shallow square tread covers the sole and continues up the curved sides for contact when the shin leans. The sock uses no zip tie, screws or adhesive.

**Status:** Printed in 95A TPU and fitted to the physical R4 robot; the socks fit well.

![CAD views showing the cuff, tread and sock fitted to the actual R4 lower-leg mesh](R4_Grip_Sock_preview.png)

## Print settings

Use **95A TPU** and print at 100% scale with the flat tread on the bed and the opening facing up. The STL is already in this orientation. Use a 0.4 mm nozzle, 0.20 mm layers, three walls, four top and bottom layers, and 20% infill. Follow the filament supplier’s temperature and build-surface guidance.

The STL was checked as one closed, consistently wound mesh and sliced locally with the Bambu Studio **P2S / Bambu TPU 95A** profile. One sock sliced into 151 layers with no supports or brim (estimate: 10.06 g and 48 minutes).

## Fit and check

1. With the leg unloaded, support the shin just above the ball. Hook one edge of the cuff over the foot and roll the opposite edge over with your thumbs. Seat the ball against the sole and check that the lip lies evenly around it.
2. Press the foot onto the floor and rock it forwards and sideways through its stance angles. Check that the cuff stays seated without twisting on the ball.

## Dimensions and adjustments

| Feature | Nominal dimension |
|---|---:|
| R4 PETG ball | Ø36.0 mm, plus up to 0.55 mm of raised texture radially |
| Spherical seat inside the sock | Ø36.2 mm |
| Narrowest cuff opening | Ø31.9 mm |
| Cuff height above ball centre | 9.3 mm |
| Outside width × overall height | 40.6 × 30.3 mm |
| Shoulder wall / central sole thickness | 2.2 / 2.9 mm |
| Tread spacing / channel width / nominal depth | 5.4 / 1.2 / 0.75 mm |

The seat and cuff were sized against the R4 textured lower-leg mesh. The free opening expands by up to about 16% during fitting, and the sole extends 3 mm beneath the nominal bare ball.

In the [editable SolidCraft model](R4_Grip_Sock.sc), reduce `capture` from 9.3 to 9.0 mm for an easier roll-on, or increase it slightly if the lip peels off under load. If the lip seats well but the ball feels too tight, increase the radial clearance `fit` from 0.10 to 0.20 mm. Change one dimension at a time and reprint one sock.
