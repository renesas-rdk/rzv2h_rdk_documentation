.. _byom_ruhmi_setup:

Set Up RUHMI MPU DRP-AI3
^^^^^^^^^^^^^^^^^^^^^^^^

`RUHMI MPU DRP-AI3 <https://github.com/renesas/ruhmi-mpu-drp-ai3/tree/Release-2026-11-30>`_ is the Renesas software package for compiling AI models for the DRP-AI and running them on the RZ/V2H.
It provides the following:

- Scripts that compile ONNX models into DRP-AI model files (``tutorials/``)
- The DRP-AI runtime source code and an example application (``apps/``)
- Camera sample applications (``how-to/sample_app/``)

This page describes how to set up RUHMI MPU DRP-AI3 in the Renesas RDK Docker cross-compilation environment.

About the Docker Cross-Compilation Environment
""""""""""""""""""""""""""""""""""""""""""""""

You do not compile AI models or build applications on the RZ/V2H RDK board.
Instead, you use a Docker container on your host PC, which Renesas provides for the RZ/V2H RDK:

- The Docker container includes a cross-compiler and an ARM64 sysroot, which is a copy of the root filesystem of the Ubuntu image for the RZ/V2H RDK.
  Applications built in the container link against the same libraries as on the board.
- The Docker container also includes the RUHMI MPU DRP-AI3 repository and the packages that it needs.
  You only need to install the DRP-AI Translator, because you must accept its license.
- Your ROS 2 workspace on the host PC (default: ``$HOME/ros2_ws``) is mounted at ``/home/ubuntu/ros2_ws`` in the container, so files that you put there are kept when the container is re-created.
- You compile models and build applications in the container, and then copy the results to the board.

The same container is used to cross-build ROS 2 applications.
For the details of the Docker cross-compilation environment, see :ref:`requirements_ros2_cross_build` and the other pages of the Development Guide in the Application Development chapter.

.. important::

   - The DRP-AI Translator runs only on x86_64.
     Model compilation therefore works only in the ``linux/amd64`` Docker container.
     You can build applications in both the ``linux/amd64`` and the ``linux/arm64`` containers.
   - The Docker container includes RUHMI MPU DRP-AI3 release ``Release-2026-11-30``.
     Use the documentation of the same release, which the links in the DRP-AI section point to.

Prerequisites
"""""""""""""

- Set up the RZ/V2H RDK with the Ubuntu 24.04 server image.
  Follow the instructions in the :ref:`Quick Setup Guide <quick_setup_rdk_guide>`.
- Download the DRP-AI Translator installer (``DRP-AI_Translator_i8-v1.11-Linux-x86_64-Install`` or later) from the `DRP-AI Translator i8 <https://www.renesas.com/software-tool/drp-ai-translator-i8>`_ page.
  The DRP-AI Translator is not included in the Docker container, because you must accept its license during installation.

Create the Docker Container
"""""""""""""""""""""""""""

The following steps are a short setup on an x86_64 Linux host PC.
For other host operating systems and the options of the setup script, see :ref:`requirements_ros2_cross_build`.

Create the Docker container with the setup script.
Press ``Enter`` at the prompts to use the default container name (``ros2_cross_build_container``) and ROS 2 workspace on the host PC (``$HOME/ros2_ws``).

.. code-block:: bash

   curl -fLO https://github.com/renesas-rdk/ros2_demo_workspace/raw/refs/heads/main/common_utils/setup_rdk_docker.sh
   chmod +x setup_rdk_docker.sh
   ./setup_rdk_docker.sh

After the script completes, access the container with ``docker exec -it ros2_cross_build_container bash``.

What the Docker Container Provides
""""""""""""""""""""""""""""""""""

The Docker container replaces the `RUHMI MPU DRP-AI3 installation guide <https://github.com/renesas/ruhmi-mpu-drp-ai3/blob/Release-2026-11-30/setup/README.md>`_.
Do not follow that guide in the Docker container.
The following table shows how the Docker container covers each of its steps:

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Step in the RUHMI MPU DRP-AI3 installation guide
     - In the Docker container
   * - 1. Preparation: install the required packages
     - Pre-installed.
   * - 1. Preparation: install the DRP-AI Translator
     - Use the ``ruhmi-translator-setup`` command, as described in `Install the DRP-AI Translator`_.
   * - 1. Preparation: install the SDK for RZ/V
     - Not needed.
       The Docker container uses its own cross-compiler and the Ubuntu-based ARM64 sysroot instead of the Yocto SDK.
   * - 3. Clone the repository
     - Pre-installed at ``/home/ubuntu/ruhmi-mpu-drp-ai3``.
   * - 4. Set environment variables
     - Set by the ``ruhmi-env`` command, as described in `Load the RUHMI Environment`_.
   * - 5. Setup RUHMI MPU DRP-AI3 environment
     - Pre-installed (spdlog in ``$REPO_ROOT/3rdparty/spdlog``).
       Do not remove the ``python3-yaml`` package, because ROS 2 needs it.

In addition, the ARM64 sysroot includes the libraries and the Wayland protocol files that the camera sample applications need, so they build with their original ``CMakeLists.txt`` files.

Install the DRP-AI Translator
"""""""""""""""""""""""""""""

Perform this step once.
The DRP-AI Translator is installed in your ROS 2 workspace, so it is kept when the Docker container is re-created.

#. On the host PC, copy the DRP-AI Translator installer to your ROS 2 workspace directory (default: ``$HOME/ros2_ws``).
   This directory is mounted at ``/home/ubuntu/ros2_ws`` in the Docker container.

   .. code-block:: bash

      cp DRP-AI_Translator_i8-v1.12-Linux-x86_64-Install $HOME/ros2_ws/

#. Start and access the Docker container:

   .. code-block:: bash

      docker exec -it ros2_cross_build_container bash

#. Run the ``ruhmi-translator-setup`` command with the path to the installer:

   .. code-block:: bash

      ruhmi-translator-setup ~/ros2_ws/DRP-AI_Translator_i8-v1.12-Linux-x86_64-Install

   The installer asks you to accept the license.
   Read the license, and then enter ``Y`` to continue.

   The command does the following:

   - Creates a Python 3.10 virtual environment in ``$ROS2_WS/.ruhmi/venv``.
     RUHMI MPU DRP-AI3 requires Python 3.10, while ROS 2 Jazzy uses the system Python 3.12.
     The virtual environment keeps the two separate.
   - Installs the DRP-AI Translator and DRP-AI Quantizer in ``$ROS2_WS/.ruhmi/DRP-AI_Translator_i8``.
   - Installs the Python packages of the DRP-AI Translator in the virtual environment.

#. (Optional) Delete the installer:

   .. code-block:: bash

      rm ~/ros2_ws/DRP-AI_Translator_i8-v1.12-Linux-x86_64-Install

.. note::

   The ``$ROS2_WS/.ruhmi`` directory contains a ``COLCON_IGNORE`` file, so ``colcon`` and ``cross-colcon-build`` skip it.

.. _ruhmi_load_env:

Load the RUHMI Environment
""""""""""""""""""""""""""

Every time you compile a model or build a RUHMI MPU DRP-AI3 application, open a shell in the Docker container and load the RUHMI environment:

.. code-block:: bash

   docker exec -it ros2_cross_build_container bash
   source ruhmi-env

The ``ruhmi-env`` command activates the Python 3.10 virtual environment and sets the following environment variables, which the RUHMI MPU DRP-AI3 documentation uses:

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Variable
     - Value
   * - ``REPO_ROOT``
     - ``/home/ubuntu/ruhmi-mpu-drp-ai3``. The RUHMI MPU DRP-AI3 repository. This variable is always set in the Docker container.
   * - ``PRODUCT``
     - ``V2H``. This variable is always set in the Docker container.
   * - ``TRANSLATOR``
     - ``$ROS2_WS/.ruhmi/DRP-AI_Translator_i8/translator/``
   * - ``QUANTIZER``
     - ``$ROS2_WS/.ruhmi/DRP-AI_Translator_i8/drpAI_Quantizer/``
   * - ``PYTHONPATH``
     - Same as ``QUANTIZER``.
   * - ``SDK``
     - The ARM64 sysroot (``$ARM64_SYSROOT``). The model compilation scripts require the ``-t $SDK`` option, but they do not use the SDK.

.. warning::

   Do not add ``source ruhmi-env`` to your ``~/.bashrc`` file, and do not build ROS 2 packages in a shell where you have loaded the RUHMI environment.
   While the Python 3.10 virtual environment is active, CMake can find Python 3.10 instead of the system Python of ROS 2, and ROS 2 builds can fail.

   Use a separate shell for RUHMI MPU DRP-AI3, or run ``deactivate`` before you build ROS 2 packages.

