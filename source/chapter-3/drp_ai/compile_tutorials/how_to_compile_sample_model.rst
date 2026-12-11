.. _how_to_compile_sample_model:

Quick Start: Compile and Run a Sample Model
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

This tutorial takes you through the whole DRP-AI workflow once, with a known-good model.
You compile the ResNet18 image classification model, build the ``tutorial_app`` example application of RUHMI MPU DRP-AI3, and run inference on the RZ/V2H RDK.

It follows `Compile with Sample Scripts <https://github.com/renesas/ruhmi-mpu-drp-ai3/blob/Release-2026-11-30/tutorials/README.md>`_ and `DRP-AI3 Application Example <https://github.com/renesas/ruhmi-mpu-drp-ai3/blob/Release-2026-11-30/apps/README.md>`_ of RUHMI MPU DRP-AI3, adapted to the Docker container.

Before you start, complete :ref:`byom_ruhmi_setup`.
Steps 1 to 4 run in the ``linux/amd64`` Docker container, because the DRP-AI Translator runs only on x86_64.

Step 1: Load the RUHMI Environment
""""""""""""""""""""""""""""""""""

Open a shell in the Docker container, and load the RUHMI environment:

.. code-block:: bash

   docker exec -it ros2_cross_build_container bash
   source ruhmi-env

Step 2: Download the ONNX Model
"""""""""""""""""""""""""""""""

Download the ResNet18 ONNX model, and then fix its batch size to 1:

.. code-block:: bash

   cd $REPO_ROOT/tutorials/

   wget https://github.com/onnx/models/raw/main/validated/vision/classification/resnet/model/resnet18-v1-7.onnx
   onnxsim resnet18-v1-7.onnx resnet18-v1-7.onnx --overwrite-input-shape 1,3,224,224

Step 3: Compile the Model
"""""""""""""""""""""""""

Compile the model with the sample script of RUHMI MPU DRP-AI3:

.. code-block:: bash

   python3 compile_onnx_model_quant.py \
       ./resnet18-v1-7.onnx \
       -o resnet18_onnx \
       -t $SDK \
       -d $TRANSLATOR \
       -c $QUANTIZER \
       --images $TRANSLATOR/../GettingStarted/tutorials/calibrate_sample/ \
       -s 1,3,224,224

The script quantizes the model to INT8 with the calibration images in the ``--images`` directory, and compiles both the model and the DRP-AI pre-processing.
When the compilation is complete, the script prints the following message:

.. code-block:: text

   =================================================
   [Wrapper finished]
      Please check 'resnet18_onnx' directory
   =================================================

The ``resnet18_onnx`` directory now contains the DRP-AI model files, and its ``preprocess`` subdirectory contains the DRP-AI pre-processing files.
:ref:`how_to_deploy_model_files` describes each file.

Step 4: Build ``tutorial_app``
""""""""""""""""""""""""""""""

Build the example application with the cross-compilation toolchain file of the Docker container:

.. code-block:: bash

   cd $REPO_ROOT/apps
   mkdir -p build
   cd build

   cmake -DCMAKE_TOOLCHAIN_FILE=$TOOLCHAINS_WS/cross.cmake ..
   make -j$(nproc)

The ``tutorial_app`` binary is generated in the ``$REPO_ROOT/apps/build`` directory.

.. note::

   The RUHMI MPU DRP-AI3 documentation uses ``-DCMAKE_TOOLCHAIN_FILE=$REPO_ROOT/apps/toolchain/runtime.cmake``.
   Do not use it in the Docker container, because it requires the Yocto SDK.

Step 5: Copy the Files to the Board
"""""""""""""""""""""""""""""""""""

``tutorial_app`` expects the model directory and the ``assets`` directory next to it.
Collect them in one directory, and copy it to the board:

.. code-block:: bash

   # In the Docker container
   mkdir -p ~/drp-ai
   cp -r $REPO_ROOT/tutorials/resnet18_onnx $REPO_ROOT/apps/assets $REPO_ROOT/apps/build/tutorial_app ~/drp-ai/
   scp -r ~/drp-ai ubuntu@<board_ip>:~/

The directory on the board looks as follows:

.. code-block:: text

   drp-ai/
      ├── tutorial_app             # Application
      ├── resnet18_onnx            # Model files
      │  ├── addr_map.txt
      │  ├── ...
      │  └── preprocess
      └── assets
         ├── sample.bmp            # Input image
         ├── synset_words_imagenet.txt
         └── ImageNetLabels.txt

Step 6: Run Inference on the Board
""""""""""""""""""""""""""""""""""

On the board, run ``tutorial_app`` as the ``ubuntu`` user:

.. code-block:: bash

   cd ~/drp-ai
   ./tutorial_app

The application classifies ``assets/sample.bmp`` and prints the top 5 results, for example:

.. code-block:: text

   [INFO ][DrpAiRuntimeWrapper] LoadModel succeeded: resnet18_onnx
   [TIME] Pre Processing Time: 1.73 msec.
   [TIME] AI Processing Time: 2.30 msec.
   Result ----------------------
     Top 1 [ 74.6%] : [beagle]
     Top 2 [  9.1%] : [English foxhound]
     ...

Next Steps
""""""""""

- To compile your own model for a camera application, see :ref:`how_to_compile_your_own_model`.
- To build and run the camera sample applications of RUHMI MPU DRP-AI3, see :ref:`build_ruhmi_applications`.
