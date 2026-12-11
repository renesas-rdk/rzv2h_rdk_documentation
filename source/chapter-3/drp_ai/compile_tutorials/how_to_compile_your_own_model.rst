.. _how_to_compile_your_own_model:

How to Compile Your Own Model
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

This page explains how to compile your own ONNX model for a camera application.
It uses YOLOX object detection as the example, and starts from the ResNet18 flow of :ref:`how_to_compile_sample_model`.

The compilation uses the same sample script, `compile_onnx_model_quant.py <https://github.com/renesas/ruhmi-mpu-drp-ai3/blob/Release-2026-11-30/tutorials/compile_onnx_model_quant.py>`_.
What changes from model to model are the settings that describe the data:

- The **model input**: shape, color order, and normalization.
  You set them with command options.
- The **application input**: the size and format of the camera image that the application gives to the DRP-AI pre-processing.
  You set it in the script.

The DRP-AI pre-processing converts the application input into the model input, as the following figure shows for ResNet and YOLOX:

.. figure:: ../../../images/HowToCompileYourOwnModel.png
   :width: 500px
   :alt: Pre-processing input and output of the sample model and of YOLOX

   Pre-processing input and output of the sample model and of YOLOX

The steps are:

#. Confirm the model input and the application input.
#. Set the normalization and the calibration images.
#. Set the pre-processing input in the script.
#. Compile the model.

Before you start, complete :ref:`byom_ruhmi_setup`, and :ref:`load the RUHMI environment <ruhmi_load_env>` in the Docker container.
Run all commands on this page in the ``$REPO_ROOT/tutorials`` directory:

.. code-block:: bash

   cd $REPO_ROOT/tutorials/

Copy your model into this directory.
Your ROS 2 workspace on the host PC (default: ``$HOME/ros2_ws``) is mounted at ``/home/ubuntu/ros2_ws`` in the Docker container, so you can put the model there on the host PC.
This example uses the YOLOX model that comes with the DRP-AI Translator, ``$TRANSLATOR/../onnx_models/YoloX-S_VOC_sparse70.onnx``.

.. seealso::

   - `Compile with Sample Scripts <https://github.com/renesas/ruhmi-mpu-drp-ai3/blob/Release-2026-11-30/tutorials/README.md>`_: The model compilation guide of RUHMI MPU DRP-AI3, including tips for INT8 quantization.
   - `DRP-AI Pre-processing Runtime <https://github.com/renesas/ruhmi-mpu-drp-ai3/blob/Release-2026-11-30/docs/PreRuntime.md>`_: All the pre-processing settings and operators.

Step 1: Confirm the Model Input and the Application Input
"""""""""""""""""""""""""""""""""""""""""""""""""""""""""

Open the model in `Netron <https://netron.app/>`_ to check the shape of its input:

.. figure:: ../../../images/netron.png
   :alt: Netron model input information
   :align: center
   :width: 500px

   Netron model input information

Check the application input in the application source code, for example, the camera resolution and pixel format.

For YOLOX:

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Item
     - YOLOX example
   * - Model input
     - ``[1, 3, 640, 640]``, RGB, pixel values from 0 to 255
   * - Camera image
     - 1920 x 1080, ``YUYV_422``
   * - Pre-processing input
     - ``[1, 1920, 1920, 2]`` (``YUYV_422``, 2 bytes per pixel).
       This is the maximum input size of the DRP-AI pre-processing.
       The application sets the actual camera size (``pre_in_shape_w`` and ``pre_in_shape_h``) at run time, so the same model files work with any camera up to 1920 x 1920.

Step 2: Set the Normalization and the Calibration Images
""""""""""""""""""""""""""""""""""""""""""""""""""""""""

The DRP-AI Quantizer quantizes the model to INT8 by using calibration data.
The sample script creates the calibration data from the images in the ``--images`` directory as follows:

#. Resize each image to the model input size given by the ``-s`` option.
#. Convert the pixel values to the range from 0 to 1, and then normalize them with ``(value - mean) / std``.

The ``mean`` and ``std`` values are set by the ``--norm_mean`` and ``--norm_std`` options.
They default to the ImageNet values (``[0.485,0.456,0.406]`` and ``[0.229,0.224,0.225]``), which ResNet uses.
The same values are also used for the normalization in the DRP-AI pre-processing, so you do not need to edit the script for normalization.

YOLOX expects pixel values from 0 to 255 without normalization.
To get this input, use ``mean = 0`` and ``std = 1/255``:

.. code-block:: bash

   --norm_mean [0,0,0] \
   --norm_std [0.00392156862745098,0.00392156862745098,0.00392156862745098]

See `Tips for INT8 Quantization <https://github.com/renesas/ruhmi-mpu-drp-ai3/blob/Release-2026-11-30/tutorials/README.md#tips-for-int8-quantization>`_ for more information about calibration.

**Choose the calibration images**

Use a subset of the training images, not the whole dataset.
The guide above recommends 100 to 500 images in total, with 20 to 50 representative images for each class.
For a detection dataset, select images until each class appears in enough of them.
One image often contains several classes, so the subset can be smaller than the number of classes multiplied by 20.
For a dataset without classes, such as a pose estimation dataset, select 100 to 500 images at random.

**Color order of the model**

The sample script converts the calibration images to RGB, and the DRP-AI pre-processing outputs RGB (``config.format_out = drpai_param.FORMAT.RGB``).
If the model was trained with BGR images, as some YOLOX models are, remove the ``cv2.cvtColor(img, cv2.COLOR_BGR2RGB)`` calls in the script and set ``config.format_out = drpai_param.FORMAT.BGR``.
Otherwise, the accuracy of the model drops.

**Memory used by the calibration**

The default calibration method (``MinMax``) needs a few GB of memory.
To limit it further, pass the ``max_intermediate_outputs`` option to the DRP-AI Quantizer, for example:

.. code-block:: bash

   -p "--opts max_intermediate_outputs 10"

The ``Entropy`` and ``Percentile`` methods (``-p "--calibrate_method Entropy"``) keep the outputs of all layers for all calibration images in memory.
Their memory grows with the number of images and the size of the model, and no option limits it.
For a large model, use these methods with fewer images, or use ``MinMax``.

Step 3: Set the Pre-processing Input in the Script
""""""""""""""""""""""""""""""""""""""""""""""""""

The DRP-AI pre-processing runtime (also called Pre-runtime) runs on the DRP-AI before the model.
It converts the image from the application into the model input, for example, YUYV 1920 x 1080 into RGB 640 x 640 for YOLOX.
The application can still do its own processing in software before this step, for example, capture the camera image or crop it.

The sample script compiles the pre-processing in the section that starts with the ``# 4. Compile pre-processing using DRP-AI Pre-processing Runtime`` comment.
It has two groups of settings:

.. list-table::
   :header-rows: 1
   :widths: 30 35 35

   * - Settings
     - Must match
     - Set by
   * - ``# 4.1.1`` input: ``config.shape_in``, ``config.format_in``, ``config.order_in``, ``config.type_in``
     - The image that the application gives to the DRP-AI
     - Editing the script
   * - ``# 4.1.2`` output: ``config.shape_out``, ``config.format_out``, ``config.order_out``, ``config.type_out``
     - The model input
     - The ``-s`` option (shape); RGB, CHW, and FP32 in the script

The script input is a 640 x 480 BGR image, as the ResNet example uses.
For YOLOX, change it to the 1920 x 1920 ``YUYV_422`` input of Step 1:

.. code-block:: diff

   # 4.1.1. Define input data of preprocessing
   - config.shape_in     = [1, 480, 640, 3]
   + config.shape_in     = [1, 1920, 1920, 2]
   - config.format_in    = drpai_param.FORMAT.BGR
   + config.format_in    = drpai_param.FORMAT.YUYV_422
   config.order_in     = drpai_param.ORDER.HWC
   config.type_in      = drpai_param.TYPE.UINT8

You can make these two changes with ``sed``:

.. code-block:: bash

   sed -i -e 's/480, 640, 3/1920, 1920, 2/g' compile_onnx_model_quant.py
   sed -i -e 's/FORMAT.BGR/FORMAT.YUYV_422/g' compile_onnx_model_quant.py

You do not need to change the output settings or the operators.
The ``op.Resize`` operator resizes the image to the ``-s`` shape, and the ``op.Normalize`` operator uses the ``--norm_mean`` and ``--norm_std`` values of Step 2.
With the YOLOX values, ``op.Normalize`` adds 0 and multiplies by 1, so the pixel values stay from 0 to 255.

.. note::

   To restore the original sample script, run ``git checkout compile_onnx_model_quant.py`` in the ``$REPO_ROOT/tutorials`` directory.

Step 4: Compile the Model
"""""""""""""""""""""""""

Compile YOLOX with the modified script:

.. code-block:: bash

   python3 compile_onnx_model_quant.py \
      $TRANSLATOR/../onnx_models/YoloX-S_VOC_sparse70.onnx \
      -o yolox_cam \
      -t $SDK \
      -d $TRANSLATOR \
      -c $QUANTIZER \
      -s 1,3,640,640 \
      --norm_mean [0,0,0] \
      --norm_std [0.00392156862745098,0.00392156862745098,0.00392156862745098] \
      --images $TRANSLATOR/../GettingStarted/tutorials/calibrate_sample/

The compiled model files are generated in the ``yolox_cam`` directory.

This sample script accepts the following options:

.. list-table::
   :widths: 28 47 25
   :header-rows: 1

   * - Option
     - Description
     - Example
   * - argument
     - ONNX model file
     - ``./model.onnx``
   * - ``-o``, ``--output_dir``
     - Output directory to save compile results
     - ``-o DIR_NAME``
   * - ``-t``, ``--toolchain_dir``
     - Cross-compilation toolchain root directory.
       The script does not use it. In the Docker container, use ``-t $SDK``.
     - ``-t $SDK``
   * - ``-d``, ``--drp_compiler_dir``
     - DRP-AI Translator directory
     - ``-d $TRANSLATOR``
   * - ``-c``, ``--quantization_tool``
     - DRP-AI Quantizer directory
     - ``-c $QUANTIZER``
   * - ``-s``, ``--input_shape``
     - AI model input node shape. It must match the input shape of the ONNX model.
     - ``-s 1,3,224,224``
   * - ``--images``
     - Directory that contains calibration images.
       If you omit it, random data is used for calibration.
     - ``--images DIR_NAME``
   * - ``--norm_mean``
     - Normalization mean for the calibration data and the pre-processing.
       Default: ``[0.485,0.456,0.406]``.
     - ``--norm_mean [0,0,0]``
   * - ``--norm_std``
     - Normalization standard deviation for the calibration data and the pre-processing.
       Default: ``[0.229,0.224,0.225]``.
     - ``--norm_std [1,1,1]``
   * - ``-q``, ``--fp16``
     - Convert to FP16
     - ``-q``
   * - ``-f``, ``--cpu_data_type``
     - Data type of the final output: ``float16`` or ``float32``. Default: ``float16``.
     - ``-f float32``
   * - ``-p``, ``--quantization_option``
     - DRP-AI Quantizer options
     - ``-p "-az"``
   * - ``--s_addr``
     - Start address for the DRP-AI object mapping. Default: ``0x00000000``.
     - ``--s_addr 0x00000000``

Next Steps
""""""""""

- Copy the ``yolox_cam`` directory to the board, as described in :ref:`how_to_deploy_model_files`.
  The same page explains how to check whether the model fits in the DRP-AI memory.
- To build a camera application that uses the model, see :ref:`build_ruhmi_applications`.

.. tip::

   If you have any questions or need further assistance, feel free to contact us on GitHub:
   `renesas-rdk <https://github.com/renesas-rdk/rzv2h_rdk_documentation>`_.
