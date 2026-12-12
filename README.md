# PenguinLens
Head tracking for RayNeo Air 3s glasses on Linux.

PenguinLens reads the glasses' motion sensors over USB, turns them into a stable head pose, and
hands that pose to OpenXR through a Monado driver. PenguinScreen2 uses it to play in VR in the
glasses; when the emulator is closed, the glasses work as a normal display again.

## Status

Early. The tracking core and the Monado driver are being prepared for their first public
release. Source will land here as it is ready.

## What it is

- A small C library that talks to the glasses over USB (libusb) and computes the head pose.
- A Monado driver that hosts that library inside `monado-service`.
- A helper that puts the glasses back in 2D mode if a session ends unexpectedly.

## Supported hardware

- RayNeo Air 3s, on x86-64 Linux (first target: Steam Deck).

## Licence

Boost Software License 1.0 (BSL-1.0); see `LICENSE`.

PenguinLens is an independent project and is not affiliated with or endorsed by RayNeo.
