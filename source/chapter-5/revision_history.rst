Revision History
----------------

+-----------+---------------+----------------------------------------------------------------+
| Revision  | Date          | Description                                                    |
+===========+===============+================================================================+
| 1.3.0     | Dec 11, 2026  | - Update the Linux kernel to version 6.18.20.                  |
|           |               | - Add support for the RZ/V2H RDK ver101 (8 GB) board; add the  |
|           |               |   Board Versions section and board-specific images and IPL     |
|           |               |   files.                                                       |
|           |               | - Replace the build tool rz-utils with rdk-utils, which builds |
|           |               |   the kernel, modules, and IPL (TF-A and U-Boot) for each      |
|           |               |   board version and Multi-OS mode, installs the build on the   |
|           |               |   board over SSH, and adds the PREEMPT_RT kernel option.       |
|           |               | - Add remoteproc support for loading CM33/CR8 firmware from    |
|           |               |   Linux, and add the RTOS-RTOS RPMsg examples.                 |
|           |               | - Replace DRP-AI TVM with RUHMI MPU DRP-AI3                    |
|           |               |   (Release-2026-11-30). The Ubuntu image, the Docker           |
|           |               |   container, and ``rzv_model`` run models compiled with RUHMI  |
|           |               |   MPU DRP-AI3; models compiled with DRP-AI TVM no longer run.  |
|           |               | - Recompile the model zoo and sample application models with   |
|           |               |   RUHMI MPU DRP-AI3, and remove the models that it cannot      |
|           |               |   compile (Gold-YOLO and RTMPose) or that have no ONNX model.  |
|           |               | - Reorganize the DRP-AI section: set up RUHMI MPU DRP-AI3 in   |
|           |               |   the Docker container, compile models, deploy model files,    |
|           |               |   and build RUHMI MPU DRP-AI3 applications. Remove the Renesas |
|           |               |   AI Applications section.                                     |
+-----------+---------------+----------------------------------------------------------------+
| 1.2.0     | Sep 11, 2026  | - Add three new sample applications: Dexterous Hand with       |
|           |               |   Tactile Sensors, Vision-Based Grasping, and Queen's Hand     |
|           |               |   Chess Robot.                                                 |
|           |               | - Use the common ``renesas_demo_*`` launch packages for the    |
|           |               |   demo applications.                                           |
+-----------+---------------+----------------------------------------------------------------+
| 1.1.1     | Jul 15, 2026  | - Add more USB Wi-Fi device support.                           |
|           |               | - Update section Cross-Compilation Environment Setup to        |
|           |               |   support multi-arch container; add Windows, macOS and         |
|           |               |   WSL2 setup guides.                                           |
|           |               | - Add workaround method for Known Issue 1.                     |
+-----------+---------------+----------------------------------------------------------------+
| 1.1.0     | May 31, 2026  | - Update Vision-Based Dexterous Hand and Rock Paper            |
|           |               |   Scissors application.                                        |
|           |               | - Update the cross-compilation process.                        |
+-----------+---------------+----------------------------------------------------------------+
| 1.0.0     | Mar 31, 2026  | - Initial release.                                             |
+-----------+---------------+----------------------------------------------------------------+