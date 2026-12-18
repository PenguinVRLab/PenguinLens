# PenguinLens
Head tracking for RayNeo Air 3s glasses on Linux.

PenguinLens reads the glasses' motion sensors over USB, turns them into a stable head pose, and
hands that pose to OpenXR through a Monado driver. PenguinScreen2 uses it to play in VR in the
glasses; when the emulator is closed, the glasses work as a normal display again.

## Status

Version 1.0.0, the first public release.

Tested on a Steam Deck.

## What it is

- A small C library that talks to the glasses over USB (libusb) and computes the head pose.
- A Monado driver that hosts that library inside `monado-service`.
- `penguinlens-2d`, a helper that puts the glasses back in 2D mode if a session ends unexpectedly.

## Supported hardware

- RayNeo Air 3s, on x86-64 Linux (first target: Steam Deck).

## Using it

If you only want to play, use the PenguinScreen2 Flatpak: the driver is built into it.

To use the glasses with another OpenXR program, build Monado with this driver. See [BUILDING.md](BUILDING.md).

## Heading drift

The view can slowly turn by itself for two reasons, and the driver corrects both.

1. The glasses reset their own motion sensor when they think they are still, which can turn a slow head movement into a
   false turn. The correction starts once the glasses have lain still for about 3 seconds. It matches one pair of Air
   3s (board 0x35, firmware of May 16 2025); on other firmware it first checks that the glasses behave the same way.
2. The motion sensor itself drifts as the glasses warm up. The glasses' compass holds the heading against this. You do not
   have to calibrate it. It starts working after a minute or two of normal looking around.

For the best start, lay the glasses down for about 5 seconds after they connect, then put them on, look straight ahead
and recentre. In PenguinScreen2, press L1+R1+L3+R3. If you put them on straight away, the view may drift a little for
the first minute or two.

If the view ever keeps turning by itself, recentre. A strong magnet or a speaker near your head can throw the compass
off; recentring fixes that, but if the magnet keeps coming and going, the turning comes back. Then turn the compass
off. If the glasses' USB connection drops and comes back, tracking starts over: recentre
then as well.

To turn the compass off, set `PENGUIN_RAYNEO_COMPASS=off`. Without the compass, the first correction on its own can
make the drift worse, so turn that off too with `PENGUIN_RAYNEO_DRIFT_FIX=off`. With the PenguinScreen2 Flatpak:

```
flatpak override --user --env=PENGUIN_RAYNEO_COMPASS=off --env=PENGUIN_RAYNEO_DRIFT_FIX=off com.penguinvrlabs.penguinscreen2
```

## Limits

- It tracks which way you look, not where you move (3DoF).
- One pair of glasses per Monado service.
- It has been tested on one pair of Air 3s glasses.
- It is written for the Air 3s. Some other RayNeo models use the same USB id; the driver will try to use them, and that
  is not tested.

## Licence

Boost Software License 1.0 (BSL-1.0); see `LICENSE`.

PenguinLens is an independent project and is not affiliated with or endorsed by RayNeo.
