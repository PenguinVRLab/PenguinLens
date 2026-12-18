# Building PenguinLens into Monado

PenguinLens is built as part of [Monado](https://gitlab.freedesktop.org/monado/monado), the open OpenXR runtime. A
script copies the driver into a Monado source tree; then you build Monado as usual.

This version is written for Monado commit `ded98428a572b264eaea6917895c85f7d131bcbe`.

## 1. Packages

On Debian 13 (trixie):

```
sudo apt install cmake ninja-build make gcc g++ pkg-config python3 git binutils libeigen3-dev \
    libusb-1.0-0-dev libudev-dev libvulkan-dev glslang-tools ca-certificates
```

These are enough to build the service. To show a picture on a screen, Monado also needs the development packages of
your window system; see Monado's own README.

## 2. Get the sources

```
git clone https://github.com/PenguinVRLab/PenguinLens.git
git clone https://gitlab.freedesktop.org/monado/monado.git
git -C monado checkout ded98428a572b264eaea6917895c85f7d131bcbe
```

## 3. Add the driver and build

```
python3 PenguinLens/monado/apply-to-monado.py monado
cmake -S monado -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DXRT_FEATURE_SERVICE=ON -DXRT_BUILD_DRIVER_PENGUIN_RAYNEO=ON
ninja -C build
sudo ninja -C build install
```

The summary that CMake prints must say `DRIVER_PENGUIN_RAYNEO: ON`.

`apply-to-monado.py --check monado` tells you whether another Monado version still fits, and `--revert monado` takes
the driver out again.

## 4. USB access

Your user needs read and write access to the glasses, USB device `1bbb:af50`. If the driver says it may not open them,
add a udev rule such as `/etc/udev/rules.d/70-penguinlens.rules`:

```
SUBSYSTEM=="usb", ATTR{idVendor}=="1bbb", ATTR{idProduct}=="af50", TAG+="uaccess"
```

Then run `sudo udevadm control --reload` and plug the glasses in again. The number in the file name must stay below 73.
The rule gives access to the user logged in at the machine, not to someone connected over ssh.

To see that it worked, find the glasses and look at who may open them:

```
lsusb -d 1bbb:af50
getfacl /dev/bus/usb/BBB/DDD
```

`lsusb` prints `Bus BBB Device DDD`; use those two numbers in the second command. A line `user:<your name>:rw-` means you
have access. The device number changes each time you plug the glasses in. On Debian, `lsusb` is in the package `usbutils`
and `getfacl` in `acl`.

This was checked on Ubuntu 26.04: without the rule the glasses could not be opened, with it and after plugging them in
again they could. SteamOS already gives the user at the machine access, so the Steam Deck needs no rule.

## 5. Run it

```
PENGUIN_RAYNEO_ENABLE=1 monado-service
```

The driver does nothing unless `PENGUIN_RAYNEO_ENABLE=1` is set.

Start with the glasses lying still on a table, pointing the way you will look, and leave them there for about 5 seconds
after they connect. Then put them on, look straight ahead and recentre in your program. In a program that cannot
recentre, straight ahead is the way they pointed on the table. The README says why, under "Heading drift".

OpenXR programs find this Monado through a variable:

```
XR_RUNTIME_JSON=/usr/local/share/openxr/1/openxr_monado.json your-program
```

To stop the service, press Enter in its terminal, or Ctrl+C once. A second Ctrl+C kills it at once and can leave the
glasses in 3D mode. A service started in the background also needs `XRT_NO_STDIN=1`, or it may stop at once.

If a session ended badly and the glasses are still in 3D mode, make sure the service has stopped, then run
`penguinlens-2d`. While another program holds the glasses, it says so and changes nothing. `penguinlens-2d --version`
names the PenguinLens commit it was built from.

## Options

All of them are environment variables, described in
`monado/src/xrt/drivers/penguin_rayneo/penguin_rayneo_interface.h`. The ones you are most likely to want:

| Variable                      | What it does                                             | Default |
| ----------------------------- | -------------------------------------------------------- | ------- |
| `PENGUIN_RAYNEO_FOV_DIAG_DEG` | diagonal field of view in degrees                        | 46      |
| `PENGUIN_RAYNEO_PITCH_DEG`    | tilts the view up or down, in degrees                    | -19     |
| `PENGUIN_RAYNEO_SBS`          | `off`: never switch the glasses to 3D mode               | on      |
| `PENGUIN_RAYNEO_DRIFT_FIX`    | `off`: do not correct the heading drift (see the README) | on      |
| `PENGUIN_RAYNEO_LOG`          | `trace`, `debug`, `info`, `warn` or `error`              | info    |
