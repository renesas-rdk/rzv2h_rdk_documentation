.. _real_time_kernel:

Real-Time Kernel
^^^^^^^^^^^^^^^^

The RZ/V2H RDK Ubuntu image ships with the standard Linux kernel, provided by the ``linux-image-rzv2h-rdk`` package.
A real-time variant of the same kernel, built with ``CONFIG_PREEMPT_RT=y``, is available as a separate package, ``linux-image-rzv2h-rdk-rt``.

Both packages install ``/boot/Image``, so only one of them can be installed at a time.
Installing one package removes the other.
To switch between the kernels, install the package that you want and reboot the board.

.. list-table::
   :header-rows: 1
   :widths: 20 40 40

   * - Kernel
     - Package
     - ``uname -r``
   * - Standard
     - ``linux-image-rzv2h-rdk``
     - ``6.18.20-rzv2h-rdk``
   * - Real-time (PREEMPT_RT)
     - ``linux-image-rzv2h-rdk-rt``
     - ``6.18.20-rzv2h-rdk-rt``

Switching to the Real-Time Kernel
"""""""""""""""""""""""""""""""""

#. On the **target board**, install the real-time kernel package:

   .. code-block:: bash

      sudo apt update
      sudo apt install linux-image-rzv2h-rdk-rt

   The ``linux-image-rzv2h-rdk`` package is removed during the installation.

#. Reboot the board:

   .. code-block:: bash

      sudo reboot

#. After logging in again, check the running kernel:

   .. code-block:: bash

      uname -r

   The output should be:

   .. code-block:: text

      6.18.20-rzv2h-rdk-rt

Switching Back to the Standard Kernel
"""""""""""""""""""""""""""""""""""""

#. On the **target board**, install the standard kernel package:

   .. code-block:: bash

      sudo apt install linux-image-rzv2h-rdk

   The ``linux-image-rzv2h-rdk-rt`` package is removed during the installation.

#. Reboot the board:

   .. code-block:: bash

      sudo reboot

#. After logging in again, check the running kernel:

   .. code-block:: bash

      uname -r

   The output should be:

   .. code-block:: text

      6.18.20-rzv2h-rdk

.. note::

   To build the real-time kernel from source instead, pass ``--variant preempt-rt`` to the ``rdk-utils`` build script.
   For details, refer to the :ref:`Custom Linux Kernel and Device Tree <build_kernel>` section.
