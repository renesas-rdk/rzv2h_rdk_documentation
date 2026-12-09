.. _hand_model_compilation:

Compile the Hand Models
^^^^^^^^^^^^^^^^^^^^^^^

This page shows how to compile the hand detection and hand landmark models that the sample applications use.
Each model follows the flow of :ref:`how_to_compile_your_own_model`; only the script and the command options differ.

The following table summarizes the models:

.. list-table::
   :header-rows: 1
   :widths: 30 15 30 25

   * - Model
     - Input shape
     - Normalization
     - Calibration images
   * - `YOLOX Hand Detection`_
     - ``1,3,640,640``
     - 0 to 255 (``mean 0``, ``std 1/255``)
     - ``selected_hands``
   * - `YOLOv8n Rock-Paper-Scissors Detection`_
     - ``1,3,640,640``
     - 0 to 1 (``mean 0``, ``std 1``)
     - ``selected_rps_hands``
   * - `MediaPipe Hand Landmark`_
     - ``1,3,224,224``
     - 0 to 1 (``mean 0``, ``std 1``)
     - ``selected_freihand``
   * - `HRNetV2 Hand Landmark`_
     - ``1,3,256,256``
     - ImageNet (default)
     - ``selected_hands``

.. _tutorial_prerequisites:

Prerequisites
"""""""""""""

Complete :ref:`byom_ruhmi_setup`, and then perform the following steps once.

#. Open a shell in the Docker container, and load the RUHMI environment:

   .. code-block:: bash

      docker exec -it ros2_cross_build_container bash
      source ruhmi-env

#. Clone the `Hand Models <https://github.com/renesas-rdk/hand_models.git>`_ repository, which contains the ONNX models, the calibration images, and the compilation scripts.

   Clone it in your ROS 2 workspace, which is mounted from the host PC, so that it is kept when the Docker container is re-created.
   The repository stores the model files with Git LFS.

   .. code-block:: bash

      cd $ROS2_WS
      git clone https://github.com/renesas-rdk/hand_models.git
      cd hand_models && git lfs pull

#. Set the hand models directory and the output directory for the compiled models:

   .. code-block:: bash

      export HAND_MODELS_DIR=$ROS2_WS/hand_models
      export DRPAI_MODELS_DIR=$ROS2_WS/drpai_models
      mkdir -p $DRPAI_MODELS_DIR

   Set these variables again in each new shell.

#. Copy the compilation scripts to the ``$REPO_ROOT/tutorials`` directory, and go to that directory:

   .. code-block:: bash

      cp $HAND_MODELS_DIR/compilation/compile_onnx_model_quant_*.py $REPO_ROOT/tutorials/
      cd $REPO_ROOT/tutorials

   The scripts must run in this directory, because they import the RUHMI MPU DRP-AI3 modules next to them.

About the Compilation Scripts
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Each ``compile_onnx_model_quant_<model>.py`` script is the RUHMI MPU DRP-AI3 sample script (``compile_onnx_model_quant.py``) with the pre-processing of the hand applications already set (Step 3 of :ref:`how_to_compile_your_own_model`).
The pre-processing takes a YUYV camera frame and crops a region of it before resizing it to the model input:

.. list-table::
   :header-rows: 1
   :widths: 50 50

   * - Script
     - Pre-processing input and crop region
   * - ``compile_onnx_model_quant_yolox_hand_fhd_crop.py``
     - 1920 x 1920, ``0,0,1920,1920``
   * - ``compile_onnx_model_quant_yolov8_fhd_crop.py``
     - 1920 x 1920, ``0,0,1920,1920``
   * - ``compile_onnx_model_quant_mp_handlandmark_fhd_crop.py``
     - 1920 x 1920, ``0,0,1920,1920``
   * - ``compile_onnx_model_quant_hrnetv2_fhd_crop.py``
     - 1920 x 1920, ``0,0,1920,1920``
   * - ``compile_onnx_model_quant_hrnetv2.py``
     - 640 x 480, ``192,0,256,256``

With the 1920 x 1920 input, the application changes the input size and the crop region at run time.
The scripts take the same options as the RUHMI MPU DRP-AI3 sample script.
For another pre-processing input, copy a script and change ``config.shape_in`` and the ``op.Crop(...)`` operator in it.

YOLOX Hand Detection
""""""""""""""""""""

The model expects pixel values from 0 to 255 without normalization.

.. code-block:: bash

   python3 compile_onnx_model_quant_yolox_hand_fhd_crop.py \
     $HAND_MODELS_DIR/palm_detection/yolox/yolox_hand.onnx \
     -o $DRPAI_MODELS_DIR/yolox_hand_fhd_crop \
     -t $SDK \
     -d $TRANSLATOR \
     -c $QUANTIZER \
     -s 1,3,640,640 \
     --norm_mean [0,0,0] \
     --norm_std [0.00392156862745098,0.00392156862745098,0.00392156862745098] \
     --images $HAND_MODELS_DIR/dataset/scripts/selected_hands/

YOLOv8n Rock-Paper-Scissors Detection
"""""""""""""""""""""""""""""""""""""

The model detects the rock, paper, and scissors hand gestures.
The Hand Models repository includes the trained model, ``yolov8n_rps_cut.onnx``.
The model expects pixel values from 0 to 1.

.. code-block:: bash

   python3 compile_onnx_model_quant_yolov8_fhd_crop.py \
     $HAND_MODELS_DIR/palm_detection/yolov8/yolov8n_rps_cut.onnx \
     -o $DRPAI_MODELS_DIR/yolov8_rps \
     -t $SDK \
     -d $TRANSLATOR \
     -c $QUANTIZER \
     -s 1,3,640,640 \
     --norm_mean [0,0,0] \
     --norm_std [1,1,1] \
     --images $HAND_MODELS_DIR/dataset/scripts/selected_rps_hands

MediaPipe Hand Landmark
"""""""""""""""""""""""

The Hand Models repository includes the MediaPipe hand landmark models in ONNX format.

The models expect pixel values from 0 to 1, and are calibrated with the ``Entropy`` method of the DRP-AI Quantizer.

.. important::

   The ``Entropy`` calibration uses a large amount of memory.
   With the 500 images of the ``selected_freihand`` directory, it needs more than 20 GB of memory, and the quantization stops on PCs with less memory.
   Use a subset of 100 images, which needs about 6 GB:

   .. code-block:: bash

      mkdir -p $HAND_MODELS_DIR/dataset/scripts/selected_freihand_100
      ls $HAND_MODELS_DIR/dataset/scripts/selected_freihand | sort | awk 'NR % 5 == 1' | \
         xargs -I{} cp $HAND_MODELS_DIR/dataset/scripts/selected_freihand/{} $HAND_MODELS_DIR/dataset/scripts/selected_freihand_100/

- Full model (best accuracy):

  .. code-block:: bash

     SPARSE_ENABLE=false python3 compile_onnx_model_quant_mp_handlandmark_fhd_crop.py \
       $HAND_MODELS_DIR/hand_landmark_estimation/mp_hand_landmark/hand_landmark_full.onnx \
       -o $DRPAI_MODELS_DIR/mp_handlandmark_fhd_crop \
       -t $SDK \
       -d $TRANSLATOR \
       -c $QUANTIZER \
       -s 1,3,224,224 \
       --norm_mean [0,0,0] \
       --norm_std [1,1,1] \
       --images $HAND_MODELS_DIR/dataset/scripts/selected_freihand_100/ \
       -p "--calibrate_method Entropy"

- Lite model:

  .. code-block:: bash

     SPARSE_ENABLE=false python3 compile_onnx_model_quant_mp_handlandmark_fhd_crop.py \
       $HAND_MODELS_DIR/hand_landmark_estimation/mp_hand_landmark/hand_landmark_lite.onnx \
       -o $DRPAI_MODELS_DIR/mp_handlandmark_lite_fhd_crop \
       -t $SDK \
       -d $TRANSLATOR \
       -c $QUANTIZER \
       -s 1,3,224,224 \
       --norm_mean [0,0,0] \
       --norm_std [1,1,1] \
       --images $HAND_MODELS_DIR/dataset/scripts/selected_freihand_100/ \
       -p "--calibrate_method Entropy"

HRNetV2 Hand Landmark
"""""""""""""""""""""

The model uses the ImageNet normalization, which is the default of the compilation script.

- Model for the hand applications (1920 x 1920 input):

  .. code-block:: bash

     python3 compile_onnx_model_quant_hrnetv2_fhd_crop.py \
       $HAND_MODELS_DIR/hand_landmark_estimation/hrnetv2/hrnetv2_onehand10k.onnx \
       -o $DRPAI_MODELS_DIR/hrnetv2_hands_fhd_crop \
       -t $SDK \
       -d $TRANSLATOR \
       -c $QUANTIZER \
       -s 1,3,256,256 \
       --images $HAND_MODELS_DIR/dataset/scripts/selected_hands/

- Model for evaluation with a VGA camera.
  It takes a 640 x 480 YUYV camera frame and crops a 256 x 256 region at its center:

  .. code-block:: bash

     python3 compile_onnx_model_quant_hrnetv2.py \
       $HAND_MODELS_DIR/hand_landmark_estimation/hrnetv2/hrnetv2_onehand10k.onnx \
       -o $DRPAI_MODELS_DIR/hrnetv2_selected_hands \
       -t $SDK \
       -d $TRANSLATOR \
       -c $QUANTIZER \
       -s 1,3,256,256 \
       --images $HAND_MODELS_DIR/dataset/scripts/selected_hands/