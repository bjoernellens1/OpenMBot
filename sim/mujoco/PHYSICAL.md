# Passive stock mBot2 qualification

Run after the bounded simulation screen. Use the same stock assembly and keep
the robot unpowered and disarmed throughout. Retain the confirmed idle-release
firmware and the existing [device recovery record](https://github.com/bjoernellens1/OpenMBot/issues/61).

1. Tare the scale and record instrument resolution and calibration uncertainty.
   Weigh the complete robot three times, lifting and repositioning it between
   readings. Record mass in grams and the configuration included in the weight.
2. With the robot level, support both tires on one horizontal support line and
   the caster on a separate horizontal, tared scale. Adjust risers to level the
   axle frame. Measure the horizontal spacing from the tire support line to the
   caster's vertical reaction line. Repeat three times. With total mass (M),
   caster scale reading (C_0) in the same mass units and spacing (L_0),
   the forward centre of mass is (x = L_0 C_0 / M). The nominal reaction is
   171.63 g for (L_0 = 60.14) mm.
3. Raise the caster platform to a known nose-up angle. Keep both support
   surfaces horizontal so their scale reactions are vertical. Measure the pitch
   (	heta) from a chassis datum and the new horizontal support spacing
   (L_	heta). Keep hands and guides clear while reading the scale.
   Record three repeats of pitch, spacing and the caster reading (C_	heta).
   The vertical centre of mass is
   (z = (xcos	heta - L_	heta C_	heta/M)/sin	heta).
4. With the tires on a level surface, slowly tilt the robot by hand until the
   first chassis contact. Record pitch from the same datum, first contacting
   part and contact location, support height and tire radius. Repeat three times.
   Keep the robot supported by hand throughout the tilt.

| Measurement | Repeat 1 | Repeat 2 | Repeat 3 | Instrument uncertainty |
| --- | --- | --- | --- | --- |
| Complete mass (g) | | | | |
| Level caster reaction (g) | | | | |
| Level horizontal spacing (mm) | | | | |
| Tilt fixture pitch (°) | | | | |
| Tilted caster reaction (g) | | | | |
| Tilted horizontal spacing (mm) | | | | |
| First chassis contact angle (°) | | | | |
| First contact part and axle-frame point (mm) | | | | |
| Axle support height and tire radius (mm) | | | | |

Publish the raw readings, the mean and sample standard deviation of each
repeated result, and the propagated instrument uncertainty for (x) and (z).
Keep the fixture pose, support points and instrument details with the readings.
Update the parameters supported by the measurements and replay the same selected
simulation policies with the updated values.

Physical policy trials require separately measured sensing and write cadence,
restraint, supervision and an independent shutdown. Keep flip training behind
the contact and energy-loss checks.
