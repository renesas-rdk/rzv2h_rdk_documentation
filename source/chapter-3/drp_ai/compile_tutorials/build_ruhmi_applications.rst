.. _build_ruhmi_applications:

Build and Run the RUHMI MPU DRP-AI3 Camera Samples
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

RUHMI MPU DRP-AI3 includes camera sample applications, for example, ``app_deeplabv3_cam`` for semantic segmentation.
Each sample compiles its own model and builds its application, as described in `AI Sample Applications <https://github.com/renesas/ruhmi-mpu-drp-ai3/blob/Release-2026-11-30/how-to/sample_app/README.md>`_.

You can follow that documentation in the Docker container, with the few changes on this page.
Before you start, complete :ref:`byom_ruhmi_setup`, and :ref:`load the RUHMI environment <ruhmi_load_env>`.

.. note::

   The ``tutorial_app`` example application is covered step by step in :ref:`how_to_compile_sample_model`.

.. _ruhmi_differences:

Differences from the RUHMI MPU DRP-AI3 Documentation
"""""""""""""""""""""""""""""""""""""""""""""""""""""

Run the commands of the RUHMI MPU DRP-AI3 documentation as written, except for the following changes:

.. list-table::
   :header-rows: 1
   :widths: 30 35 35

   * - Item
     - RUHMI MPU DRP-AI3 documentation
     - Docker container
   * - CMake toolchain file
     - ``-DCMAKE_TOOLCHAIN_FILE=$REPO_ROOT/apps/toolchain/runtime.cmake``
     - ``-DCMAKE_TOOLCHAIN_FILE=$TOOLCHAINS_WS/cross.cmake``
   * - Copy files to the board
     - Copies the archive from the host PC.
     - The archive is created in ``/home/ubuntu`` in the Docker container. Copy it to the board as described in `Deploy to the RZ/V2H RDK`_.

For example, the build command of the ``app_deeplabv3_cam`` sample application changes as follows:

**RUHMI MPU DRP-AI3 documentation:**

.. code-block:: bash

   cmake -DCMAKE_TOOLCHAIN_FILE=$REPO_ROOT/apps/toolchain/runtime.cmake -DAPP_NAME=app_deeplabv3_cam ..

**Docker container:**

.. code-block:: bash

   cmake -DCMAKE_TOOLCHAIN_FILE=$TOOLCHAINS_WS/cross.cmake -DAPP_NAME=app_deeplabv3_cam ..

.. warning::

   Do not use ``runtime.cmake`` in the Docker container.
   It requires the Yocto SDK, which the Docker container does not include.

Deploy to the RZ/V2H RDK
""""""""""""""""""""""""

The files that you need to copy to the board are listed in the RUHMI MPU DRP-AI3 documentation of each application.
For the camera sample applications, the documentation creates an archive, for example, ``sample_deeplabv3.tar.gz``, in the ``/home/ubuntu`` directory of the Docker container.

Copy the files from the Docker container to the board, for example, with ``scp``:

.. code-block:: bash

   # In the Docker container
   scp /home/ubuntu/sample_deeplabv3.tar.gz ubuntu@<board_ip>:~/

Then, on the board, extract the archive and run the application:

.. code-block:: bash

   tar xvfz sample_deeplabv3.tar.gz
   cd sample_deeplabv3_cam/
   ./app_deeplabv3_cam

.. note::

   - The Ubuntu image for the RZ/V2H RDK already includes the DRP-AI driver (``/dev/drpai0``).
     The DRP-AI runtime is built into each application, so you only need to copy the application binary and the model files.
   - The RUHMI MPU DRP-AI3 documentation switches to the ``root`` user with ``su`` before running an application.
     This is necessary on the Yocto-based image, but not on the Ubuntu image for the RZ/V2H RDK.
     Run the application as the ``ubuntu`` user.
