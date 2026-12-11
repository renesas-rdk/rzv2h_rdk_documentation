.. _linux_kernel_and_device_tree:

Overview
^^^^^^^^

`rdk-utils <https://github.com/renesas-rdk/rdk-utils>`_ builds the Linux kernel, the kernel modules, and the IPL for the RZ/V2H RDK ver1 (16 GB) and ver101 (8 GB) from source with one script, ``build.sh``.
The same script checks the build and installs it on a running board over SSH.

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Component
     - Content
   * - Linux kernel
     - Linux kernel ``|kernel_release|``: ``Image``, device trees (DTBs), device tree overlays (DTBOs), and in-tree modules from `linux-rz <https://github.com/renesas-rdk/linux-rz>`_.
       Optionally, the PREEMPT_RT kernel ``|kernel_release_rt|``.
   * - Out-of-tree modules
     - ``mmngr``, ``mmngrbuf``, ``vspm``, ``vspm_if``, ``mali_kbase`` (Mali-G31 GPU driver), and ``uvcs_drv`` (video codec driver).
   * - IPL
     - BL2 and FIP (TF-A BL31 and U-Boot) for each board version and RZ/V2H Multi-OS mode.

The typical flow is as follows:

.. code-block:: bash

   ./build.sh doctor rzv2h-rdk                                    # check and install the host tools
   ./build.sh rzv2h-rdk                                           # build the kernel and modules
   ./build.sh rzv2h-rdk verify                                    # check the build on the host PC
   ./build.sh rzv2h-rdk install <user>@<board-ip> --reboot        # install it on the board

Both board versions use the same kernel and modules. Only the IPL and the device tree that U-Boot loads differ.

You can use ``build.sh`` in two ways, with the same result:

- **GUI mode:** run ``./build.sh`` without arguments to open an interactive menu. Recommended if you are new to rdk-utils. See `Interactive Menu (GUI Mode)`_.
- **Command line:** run ``./build.sh rzv2h-rdk <target>``, as in the rest of this page. Use it in scripts and CI.

.. seealso::

   The rdk-utils repository documents every command and option:

   - `README <https://github.com/renesas-rdk/rdk-utils/blob/main/README.md>`_: Step-by-step tasks.
   - `Command reference <https://github.com/renesas-rdk/rdk-utils/blob/main/docs/commands.md>`_: Every target, option, and environment variable.
   - `RZ/V2H RDK board page <https://github.com/renesas-rdk/rdk-utils/blob/main/docs/boards/rzv2h-rdk.md>`_: What is specific to the RZ/V2H RDK.
   - `Build a kernel module of your own <https://github.com/renesas-rdk/rdk-utils/blob/main/docs/own-module.md>`_.
   - `Troubleshooting <https://github.com/renesas-rdk/rdk-utils/blob/main/docs/troubleshooting.md>`_.

Prerequisites
^^^^^^^^^^^^^

- An Ubuntu 24.04 host PC, or a Docker container based on Ubuntu 24.04.
- About 10 GB of free disk space.
  The first build downloads several GB of sources.
- To install the build: the board runs Linux, you can log in with ``ssh <user>@<board-ip>``, and the user can run ``sudo``.

#. Clone rdk-utils:

   .. code-block:: bash

      git clone https://github.com/renesas-rdk/rdk-utils.git
      cd rdk-utils

   The kernel, TF-A, U-Boot, and out-of-tree module sources are fetched automatically on the first build, into ``workspace/rzv2h-rdk/``.
   To put them on another disk, set ``WORKSPACE_ROOT``, for example, ``WORKSPACE_ROOT=/data/ws ./build.sh rzv2h-rdk``.

#. Check the host PC.
   ``doctor`` lists the missing tools, and then asks before it installs them with ``apt``:

   .. code-block:: bash

      ./build.sh doctor rzv2h-rdk

#. Download the vendor tarballs.
   ``mali_kbase`` and ``uvcs_drv`` are built from proprietary tarballs that are not in the repository.
   Download them from the **RZ/V2H AI SDK v8.00** and copy them to ``boards/rzv2h-rdk/vendor/``:

   - ``mali-g31_km_v1.3.0.tar.gz``
   - ``uvcs_kernel_package_v4.3.4.0.tar.bz2``

   See `boards/rzv2h-rdk/vendor/README.md <https://github.com/renesas-rdk/rdk-utils/blob/main/boards/rzv2h-rdk/vendor/README.md>`_ for the paths in the SDK and the SHA-256 checksums.

   .. note::

      Without the tarballs, the build skips these two modules and ends with an ``Important: ...`` line that names them.
      ``install`` then keeps the ``mali_kbase.ko`` and ``uvcs_drv.ko`` files that the board already has, if they fit the new kernel.

.. _rdk_utils_menu:

Interactive Menu (GUI Mode)
^^^^^^^^^^^^^^^^^^^^^^^^^^^

Run ``build.sh`` without arguments in a terminal to open the menu:

.. code-block:: bash

   ./build.sh

The menu is a full-screen dialog in the terminal, so it also works over SSH.
It supports the keyboard and the mouse.
It needs the ``dialog`` package, and offers to install it if it is missing.
On the first start, select the board **rzv2h-rdk**.

.. code-block:: text

   ┌──────────────────────── rdk-utils: rzv2h-rdk ─────────────────────────┐
   │ Board:        RZ/V2H Robotic Development Kit (RDK), ver1 and ver101   │
   │               (rzv2h-rdk)                                             │
   │ Kernel type:  standard                                                │
   │ IPL_BOARDS:   ver101                                                  │
   │ IPL_MODE:     remoteproc                                              │
   │ Built:        |kernel_release|                                       │
   │ Output:       workspace/rzv2h-rdk/deploy                              │
   │ ┌───────────────────────────────────────────────────────────────────┐ │
   │ │R  Run again                     build the kernel, starts at once  │ │
   │ │1  Build the kernel              Image, DTBs, modules, to install  │ │
   │ │2  Put the build on a board      over the network                  │ │
   │ │3  Build the IPL                 boot loader, flashed separately   │ │
   │ │4  Change kernel options         menuconfig                        │ │
   │ │5  Reset ...                     discard config or source changes  │ │
   │ │6  Delete the build output       sources are kept                  │ │
   │ │-  --------------------------------------------------------------- │ │
   │ │S  Settings                      board, kernel type, options       │ │
   │ │T  Check this PC                 install missing tools             │ │
   │ └───────────────────────────────────────────────────────────────────┘ │
   ├───────────────────────────────────────────────────────────────────────┤
   │                     <Select>            < Exit >                      │
   └───────────────────────────────────────────────────────────────────────┘

The lines above the list show the board, the kernel type, the IPL options, and what is built.
Each menu entry runs a ``build.sh`` command:

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Menu entry
     - What it does
   * - **1 Build the kernel**
     - Builds the kernel ``Image``, the device trees and overlays, the in-tree modules, and the out-of-tree modules, and collects them in the deploy tree (``./build.sh rzv2h-rdk``).
       Before it runs, it lists each step and what the step builds.
       When it ends, it checks the deploy tree (``./build.sh rzv2h-rdk verify``) and shows the result.
   * - **2 Put the build on a board**
     - Asks for ``<user>@<board-ip>`` and the password, checks the login and ``sudo``, and then installs the build (``./build.sh rzv2h-rdk install``).
       It checks the deploy tree first, and copies nothing if the check fails.
   * - **3 Build the IPL**
     - Builds BL2 and FIP for ``IPL_BOARDS`` and ``IPL_MODE`` (``./build.sh rzv2h-rdk ipl``).
       It does not write the IPL to the board. See :ref:`build_ipl`.
   * - **4 Change kernel options**
     - Opens ``menuconfig``, and then offers to build with the new options.
   * - **5 Reset ...**
     - Discards your changes, after a confirmation:
       ``kernel defconfig`` restores the default kernel configuration,
       ``kernel reset-src`` and ``modules reset-src`` discard your changes to the sources,
       and ``ipl force`` discards your changes to the IPL sources and then builds the IPL.
   * - **6 Delete the build output**
     - Removes the build output and keeps the sources (``./build.sh rzv2h-rdk clean``).
   * - **S Settings**
     - Selects the board, the kernel type (standard or PREEMPT_RT), ``IPL_BOARDS``, and ``IPL_MODE``.
   * - **T Check this PC**
     - Lists the missing host tools, and asks before it installs them (``./build.sh doctor rzv2h-rdk``).
   * - **R Run again**
     - Repeats the last command. It asks first when the command discards something, and asks for the board again for an install.

- Before it runs, each entry explains what it does, shows the matching ``./build.sh`` command, and asks for confirmation.
- During a build, the menu shows each step with its state and duration, and the last line of the log.
  Press **Esc** or click to cancel.
  The full logs are in ``workspace/rzv2h-rdk/logs/``.
- The menu builds the kernel, the device trees, and the modules together, because ``install`` copies only a complete deploy tree.
  After a change, for example, to a device tree, only what changed is built again.
  To build one target alone, use the command line, for example, ``./build.sh rzv2h-rdk kernel``.
- The menu remembers the board, the kernel type, the options, and the board address for the next start.
  It saves the password only if you allow it.

``./build.sh --menu`` opens the menu even with arguments, and ``--no-menu`` never opens it.
Without a terminal, for example, in scripts and CI, ``build.sh`` never opens the menu or prompts.

The rest of this page uses the command line.
Each step has a matching menu entry.

Build the Kernel and Modules
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

#. Build the kernel, the out-of-tree modules, and the deploy tree:

   .. code-block:: bash

      ./build.sh rzv2h-rdk

   The build prints ``==> rzv2h-rdk: <target> all`` at the start of each step.
   A line ``Important: ...`` at the end names something that you must do on the board.

#. Check the result on the host PC.
   No board is needed:

   .. code-block:: bash

      ./build.sh rzv2h-rdk verify

   ``verify`` ends with ``0 failed``:

   .. code-block:: text

      Result
        <n> passed, 0 failed

The output is in ``workspace/rzv2h-rdk/deploy/``, in the layout of the board root filesystem:

.. list-table::
   :header-rows: 1
   :widths: 50 50

   * - Path in ``workspace/rzv2h-rdk/deploy/``
     - Content
   * - ``boot/Image``
     - Kernel image
   * - ``boot/dtb/renesas/rzv2h-rdk-{ver1,ver101}.dtb``
     - Base device trees
   * - ``boot/dtb/renesas/overlays/rzv2h-rdk-*.dtbo``
     - Device tree overlays
   * - ``usr/lib/modules/<release>/``
     - In-tree modules and out-of-tree modules (``extra/``)
   * - ``deploy-info.txt``
     - Build information: board, variant, release, kernel source, and the modules that the build left out

``./build.sh rzv2h-rdk`` does not build the IPL, because the board boots a new kernel with its current IPL.
To build the IPL, see :ref:`build_ipl`.

.. tip::

   In the menu, select **1 Build the kernel**.
   It also checks the result.
   See `Interactive Menu (GUI Mode)`_.

Install the Build on the Board
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

``install`` copies the deploy tree to the running board over SSH.
It writes ``/boot/Image``, the device trees, the overlays, and ``/usr/lib/modules/<release>/``.
It never writes the IPL or ``/boot/uEnv.txt``.

.. warning::

   ``install`` overwrites the kernel, the device trees, and the module tree on the board, and ``--reboot`` restarts it.
   If the new kernel does not boot, ``--restore`` cannot reach the board.
   Read `Recovering an Unbootable Board`_ first.

#. Try the login and ``sudo``.
   This step copies nothing:

   .. code-block:: bash

      SSHPASS=<password> ./build.sh rzv2h-rdk install <user>@<board-ip> --check

#. Install and reboot:

   .. code-block:: bash

      SSHPASS=<password> ./build.sh rzv2h-rdk install <user>@<board-ip> --reboot

   Leave out ``SSHPASS`` if you log in with an SSH key and have passwordless ``sudo``.

``install`` runs ``verify`` first, and copies nothing if it fails.
Before it changes the board, it saves every file that it replaces in ``workspace/rzv2h-rdk/backup/<time>/`` on the host PC.
After the reboot, every check line starts with ``ok``:

.. code-block:: text

   board back after ~20s
     ok    running |kernel_release|
     ok    it is the installed build (...)

If the kernel of the board is a Debian package, ``install`` puts the package on hold with ``apt-mark hold``, so that ``apt upgrade`` does not replace your kernel.

To undo the install, restore the newest backup and reboot:

.. code-block:: bash

   SSHPASS=<password> ./build.sh rzv2h-rdk install <user>@<board-ip> --restore --reboot

To restore an older backup, name it with ``--restore <time>``.

.. note::

   U-Boot loads ``/boot/Image`` from partition 2 of the microSD card.
   If the root filesystem is on another device, for example, an NVMe SSD, ``install`` writes to that device, and the check after the reboot prints ``FAIL  the board runs another build``.

Build Commands
^^^^^^^^^^^^^^

Run ``./build.sh help rzv2h-rdk`` for the full help.

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Command
     - Description
   * - ``./build.sh rzv2h-rdk``
     - Same as ``./build.sh rzv2h-rdk all``: runs ``doctor``, ``kernel``, ``modules``, and ``deploy``.
   * - ``./build.sh rzv2h-rdk kernel [<sub_command>]``
     - ``all`` (default) | ``menuconfig`` | ``defconfig`` | ``clean`` | ``reset-src``
   * - ``./build.sh rzv2h-rdk modules [<sub_command>] [<module>]``
     - ``all`` (default) | ``clean`` | ``reset-src``. Without ``<module>``, handles all modules in build order. Build the kernel first.
   * - ``./build.sh rzv2h-rdk ipl [<sub_command>]``
     - ``all`` (default) | ``force`` | ``clean``. See :ref:`build_ipl`.
   * - ``./build.sh rzv2h-rdk deploy``
     - Collects the build output in ``workspace/rzv2h-rdk/deploy/``.
   * - ``./build.sh rzv2h-rdk verify``
     - Checks the deploy tree on the host PC.
   * - ``./build.sh rzv2h-rdk install <user>@<board-ip> [options]``
     - Installs the deploy tree on the board. Options: ``--reboot``, ``--check``, ``--restore [<time>]``, ``--wait <seconds>``, ``--password <pw>``.
   * - ``./build.sh rzv2h-rdk clean``
     - Removes the build output. Keeps the sources and the kernel ``.config``.

Global options: ``--variant <name>`` selects the kernel variant, and ``-j <n>`` sets the number of parallel make jobs.

.. _build_kernel:

Custom Linux Kernel and Device Tree
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Kernel Source and Configuration
"""""""""""""""""""""""""""""""

The kernel source is in ``workspace/rzv2h-rdk/linux/``.
Edit the source there, and then build, check, and install again:

.. code-block:: bash

   ./build.sh rzv2h-rdk
   ./build.sh rzv2h-rdk verify
   SSHPASS=<password> ./build.sh rzv2h-rdk install <user>@<board-ip> --reboot

The build uses your changes and prints a line ``Modified source: ...``.
A second build rebuilds only what changed.
To discard your changes and go back to the pinned source, run ``./build.sh rzv2h-rdk kernel reset-src``.

To change the kernel configuration:

- **With menuconfig:** run ``./build.sh rzv2h-rdk kernel menuconfig``, and then ``./build.sh rzv2h-rdk``.
  Later builds keep your ``.config``, and print ``Keeping the customized .config``.
  ``./build.sh rzv2h-rdk kernel defconfig`` discards it and goes back to the default configuration.
- **In the defconfig file:** edit ``workspace/rzv2h-rdk/linux/arch/arm64/configs/renesas_defconfig``, and then run ``./build.sh rzv2h-rdk kernel``.
  This keeps the change in a file that you can commit and share.
  If you have used ``menuconfig`` before, run ``./build.sh rzv2h-rdk kernel defconfig`` first, because a customized ``.config`` takes precedence over the defconfig file.

To build the PREEMPT_RT kernel, add ``--variant preempt-rt``.
``verify`` and ``install`` take the variant from the deploy tree:

.. code-block:: bash

   ./build.sh rzv2h-rdk --variant preempt-rt
   ./build.sh rzv2h-rdk verify
   SSHPASS=<password> ./build.sh rzv2h-rdk install <user>@<board-ip> --reboot

The PREEMPT_RT kernel has its own release, ``|kernel_release_rt|``, so its module tree sits next to the standard one on the board.
``/boot/Image`` is one file, so the board boots the variant that you installed last.

.. tip::

   To check an option in the running kernel, run on the **target board**:

   .. code-block:: bash

      zcat /proc/config.gz | grep CONFIG_<option_name>

.. _modify_dts:

Device Tree
"""""""""""

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - File
     - Location in ``workspace/rzv2h-rdk/linux/``
   * - Base DTS
     - ``arch/arm64/boot/dts/renesas/rzv2h-rdk-ver1.dts``, ``rzv2h-rdk-ver101.dts``
   * - Overlays
     - ``arch/arm64/boot/dts/renesas/overlays/rzv2h-rdk-*.dts``

After editing, build, check, and install again as described in `Kernel Source and Configuration`_.
The build rebuilds only the changed device trees.

Overlays are enabled at boot through ``/boot/uEnv.txt``, which ``install`` never writes.
To set it up once on a board, copy the template `boards/rzv2h-rdk/boot/uEnv.txt <https://github.com/renesas-rdk/rdk-utils/blob/main/boards/rzv2h-rdk/boot/uEnv.txt>`_ to ``/boot/uEnv.txt``, and set ``enable_overlay_<name>=1`` for each overlay.
See :ref:`device_tree_overlay`.

.. _build_ipl:

IPL (BL2 and FIP)
^^^^^^^^^^^^^^^^^

The release package provides the IPL in the default remoteproc mode, inside the microSD card image and as xSPI files.
Build it from source to use another Multi-OS mode or to modify TF-A or U-Boot.

.. warning::

   A wrong or interrupted IPL write leaves the board unable to boot.
   ``build.sh`` only builds the IPL; you write it yourself.
   A new kernel does not need a new IPL, so write the IPL only when you need to.

Two options select the IPL.
Set them in the environment, or under **Settings** in the menu:

.. list-table::
   :header-rows: 1
   :widths: 20 20 60

   * - Variable
     - Default
     - Choices
   * - ``IPL_BOARDS``
     - ``ver101``
     - ``ver101``, ``ver1``, or ``"ver1 ver101"``
   * - ``IPL_MODE``
     - ``remoteproc``
     - ``remoteproc``, ``ca55-1.8ghz``, or ``cm33-coldboot``

``IPL_MODE`` sets which core starts the CM33 and CR8 cores, and the CA55 clock:

.. list-table::
   :header-rows: 1
   :widths: 20 40 15 25

   * - ``IPL_MODE``
     - Mode
     - Boot device
     - ``enable_overlay_remoteproc=1`` in ``/boot/uEnv.txt``
   * - ``remoteproc`` (default)
     - Linux starts the CM33 and CR8 cores with remoteproc, or U-Boot starts them.
     - xSPI or SD
     - Keep it.
   * - ``ca55-1.8ghz``
     - BL2 loads the CM33 firmware, and the CA55 runs at 1.8 GHz.
     - xSPI only
     - Remove it, or comment it out with ``#``.
   * - ``cm33-coldboot``
     - The CM33 boots first and starts the CA55.
     - xSPI only
     - Remove it, or comment it out with ``#``.

Build the IPL, or select **3 Build the IPL** in the menu:

.. code-block:: bash

   ./build.sh rzv2h-rdk ipl                                  # ver101, remoteproc mode
   IPL_BOARDS="ver1 ver101" ./build.sh rzv2h-rdk ipl         # both board versions
   IPL_MODE=ca55-1.8ghz ./build.sh rzv2h-rdk ipl             # another mode

Build the kernel with the same ``IPL_MODE``.
In the ``ca55-1.8ghz`` mode, the ``kernel`` target applies the CA55 1.8 GHz OPP patch to the kernel tree, and in the other modes it takes the patch out again:

.. code-block:: bash

   IPL_MODE=ca55-1.8ghz ./build.sh rzv2h-rdk

The TF-A and U-Boot sources are in ``workspace/rzv2h-rdk/ipl-work/``.
``ipl`` builds a source tree with local changes as it is, and prints ``Modified source: ...``.
``ipl force`` discards the local changes and patches the sources again.

The output is in ``workspace/rzv2h-rdk/ipl-out/rzv2h-rdk-<ver>/``:

.. list-table::
   :header-rows: 1
   :widths: 50 50

   * - File
     - Use
   * - ``bl2_bp_spi-rzv2h-rdk-<ver>.srec`` / ``.bin``
     - BL2 for xSPI boot
   * - ``bl2_bp_esd-rzv2h-rdk-<ver>.srec`` / ``.bin``
     - BL2 for SD boot (not built in the ``ca55-1.8ghz`` and ``cm33-coldboot`` modes)
   * - ``fip-rzv2h-rdk-<ver>.srec`` / ``.bin``
     - FIP (BL31 and U-Boot)
   * - ``Flash_Writer_SCIF_RZV2H_DEV_INTERNAL_MEMORY.mot``
     - Flash Writer for SCIF download mode
   * - ``ipl-info.md``
     - Options and flash addresses of this build

.. warning::

   Flash the IPL that matches the board.
   A ver101 IPL on a ver1 board, or a ver1 IPL on a ver101 board, programs the wrong DDR configuration.

**Flash to xSPI:** follow :ref:`Quick Setup Guide - Option 2: xSPI Boot Mode <quick_setup_rdk_guide>` to start the Flash Writer, and then write each file with ``XLS2``.
The addresses depend on the mode (``Program Top Address`` / ``Qspi Save Address``, in hexadecimal):

.. list-table::
   :header-rows: 1
   :widths: 31 23 23 23

   * - Mode
     - ``bl2_bp_spi-rzv2h-rdk-<ver>.srec``
     - ``fip-rzv2h-rdk-<ver>.srec``
     - CM33 firmware
   * - ``remoteproc``
     - ``8101E00`` / ``0``
     - ``0`` / ``60000``
     - None
   * - ``ca55-1.8ghz``
     - ``8101E00`` / ``0``
     - ``0`` / ``60000``
     - ``0`` / ``202000``
   * - ``cm33-coldboot``
     - ``8101E00`` / ``100000``
     - ``0`` / ``280000``
     - Built and written with the CM33 FSP project

``ipl-info.md`` lists the addresses of each build.
In the ``ca55-1.8ghz`` mode, write the IPL before you boot the kernel of that build.

**Flash to microSD card** (``remoteproc`` mode only).
Run on the host PC, with the card unmounted:

.. code-block:: bash

   cd workspace/rzv2h-rdk/ipl-out/rzv2h-rdk-<ver>
   sudo dd if=bl2_bp_esd-rzv2h-rdk-<ver>.bin of=/dev/sdX bs=512 skip=1 seek=1 conv=notrunc
   sudo dd if=fip-rzv2h-rdk-<ver>.bin of=/dev/sdX bs=512 seek=768 conv=notrunc
   sync

``skip=1 seek=1`` keeps sector 0 (the partition table) intact.

After you write the IPL, set or remove ``enable_overlay_remoteproc=1`` in ``/boot/uEnv.txt``, as the ``IPL_MODE`` table above shows.

Recovering an Unbootable Board
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

**The board boots, but misbehaves after install:** restore the backup with ``install --restore --reboot``, as described in `Install the Build on the Board`_.

**The board does not boot after install:** ``--restore`` needs SSH, so restore the files from a PC:

#. Power off the board, remove the microSD card, and insert it into a Linux PC.

#. Mount the root filesystem partition (replace ``/dev/sdX2`` with the actual device):

   .. code-block:: bash

      sudo mkdir -p /mnt/rootfs
      sudo mount /dev/sdX2 /mnt/rootfs

#. Extract the backup of the install, which is on the host PC in ``workspace/rzv2h-rdk/backup/<time>/``.
   ``files.tar.gz`` holds the replaced files with paths relative to ``/``, and ``new-files.txt`` lists the files that the install added:

   .. code-block:: bash

      sudo tar xzpf workspace/rzv2h-rdk/backup/<time>/files.tar.gz -C /mnt/rootfs --keep-directory-symlink

   Alternatively, copy the files from the original RZ/V2H RDK image:

   - ``/mnt/rootfs/boot/Image``
   - ``/mnt/rootfs/boot/dtb/renesas/``
   - ``/mnt/rootfs/usr/lib/modules/<release>/``

#. Check ``/mnt/rootfs/boot/uEnv.txt`` against the template.
   ``install`` does not change it, but a wrong ``uEnv.txt`` also stops the boot.

#. Unmount the partition, and then reinsert the card into the board:

   .. code-block:: bash

      sudo umount /mnt/rootfs

**The board does not start after an IPL write:** the Flash Writer runs from internal RAM and is loaded over the serial port, so a bad IPL does not stop it.
Put the board in SCIF download mode, and write an IPL that is known to work for your board version.
In the ``remoteproc`` mode, a microSD card with the IPL in its raw area is a second way to boot.
