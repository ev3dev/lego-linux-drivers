lego-linux-drivers
==================

LEGO MINDSTORMS and LEGO WeDo drivers for Linux from the [ev3dev project].

These drivers can be used on the LEGO MINDSTORMS EV3 Intelligent brick as part
of the [ev3dev kernel] or on anything else that runs Linux with the [dkms
package]. This repository is included as a submodule in both of the linked
repositories, so you probably don't want to clone this repository directly.
Follow the links for more information.

You can also browse the online [documentation].

Kernel configuration
--------------------

`ev3dev_defconfig` is the configuration of the ev3dev kernel for the EV3. To use
it, run this in the kernel source:

    make ARCH=arm KCONFIG_ALLCONFIG=drivers/lego/ev3dev_defconfig alldefconfig

To save changes:

    make ARCH=arm savedefconfig
    mv defconfig drivers/lego/ev3dev_defconfig

With `O=<dir>`, the `defconfig` file is in that folder instead.

[ev3dev project]: http://www.ev3dev.org
[ev3dev kernel]: https://github.com/ev3dev/ev3dev-kernel
[dkms package]: https://github.com/ev3dev/lego-linux-drivers-dkms
[documentation]: http://docs.ev3dev.org/projects/lego-linux-drivers/en/ev3dev-buster/
