.. _how_to_deploy_model_files:

How to Deploy Model Files
^^^^^^^^^^^^^^^^^^^^^^^^^

This page is a reference for the model files that RUHMI MPU DRP-AI3 generates.
It explains which files the board needs, how to check whether a model fits in the DRP-AI memory, and where to put the files on the board.

Collect the Model Files
"""""""""""""""""""""""

After compiling the model, you obtain the following files in the output directory (the ``-o`` option of the compile script).

Example of the model files for ``resnet18``:

.. code-block:: text

   resnet18_onnx/
      ├── addr_map.txt
      ├── addr_map.yaml
      ├── aimac_cmd.bin
      ├── aimac_desc.bin
      ├── aimac_param_cmd.bin
      ├── aimac_param_desc.bin
      ├── data_in_list.txt
      ├── data_out_list.txt
      ├── drp_config.mem
      ├── drp_desc.bin
      ├── drp_lib_info.txt
      ├── drp_param.bin
      ├── drp_param_info.txt
      ├── drp_param.txt
      ├── prepost_auto.yaml
      ├── weight.bin
      ├── resnet18_onnx_addr_map.txt
      ├── resnet18_onnx_cycle_estimation.png
      ├── resnet18_onnx_summary.xlsx
      └── preprocess
         ├── addr_map.txt
         ├── aimac_cmd.bin
         ├── aimac_desc.bin
         ├── aimac_param_cmd.bin
         ├── aimac_param_desc.bin
         ├── drp_config.mem
         ├── drp_desc.bin
         ├── drp_param.bin
         ├── drp_param_info.txt
         ├── preprocess.yaml
         └── weight.bin

- The files in the top-level directory are the AI model object files for the DRP-AI.
- The ``preprocess`` directory contains the DRP-AI pre-processing runtime object files.
- If the compile script also compiles post-processing, for example, for the ``app_deeplabv3_cam`` sample application, a ``postprocess`` directory is also generated.

The ``<model>_addr_map.txt``, ``<model>_cycle_estimation.png``, and ``<model>_summary.xlsx`` files are reports of the compilation, such as the memory map and the estimated processing time of each layer.
They are not required for deployment on the RZ/V2H RDK board, but they are useful for debugging and for checking the model performance.

The DRP-AI runtime and the DRP-AI pre-processing runtime read only the files in the following table.
The other files (``addr_map.yaml``, ``drp_lib_info.txt``, ``drp_param.txt``, ``preprocess/preprocess.yaml``, and the reports above) are not read at runtime, and you can leave them out when you deploy the model.

.. list-table:: Model files read at runtime
   :header-rows: 1
   :widths: 25 75

   * - Directory
     - Files
   * - Top level
     - ``addr_map.txt``, ``data_in_list.txt``, ``data_out_list.txt``, ``drp_param_info.txt``, ``prepost_auto.yaml``, ``aimac_cmd.bin``, ``aimac_desc.bin``, ``aimac_param_cmd.bin``, ``aimac_param_desc.bin``, ``drp_config.mem``, ``drp_desc.bin``, ``drp_param.bin``, ``weight.bin``
   * - ``preprocess``
     - ``addr_map.txt``, ``drp_param_info.txt``, ``aimac_cmd.bin``, ``aimac_desc.bin``, ``aimac_param_cmd.bin``, ``aimac_param_desc.bin``, ``drp_config.mem``, ``drp_desc.bin``, ``drp_param.bin``, ``weight.bin``

.. note::

   Keep only one ``prepost_*.yaml`` file in the top-level directory.
   The DRP-AI runtime reads ``prepost_*.yaml`` and, if it finds none, any other ``*.yaml`` file in the directory.

Calculate the Memory Size Used by the Model
"""""""""""""""""""""""""""""""""""""""""""

The memory size of a model tells you whether the model fits in the DRP-AI memory area, together with the DRP-AI pre-processing runtime objects.

The ``addr_map.txt`` file in the top-level directory of the model files contains the memory map of the model.
Each line represents a memory block with its start address and size, relative to the start of the model.

**How to calculate the memory size used by the model?**

- Open the ``addr_map.txt`` file with a text editor. For example, for ``resnet18``:

  .. code-block:: text
     :emphasize-lines: 12

     data_in 0 93000
     data 93000 b8800
     data_out 14b800 7d0
     work 14c000 80
     weight 14c080 b527c0
     drp_config c9e880 a9ea8
     aimac_param_cmd d48740 1140
     aimac_param_desc d49880 340
     aimac_cmd d49bc0 6630
     aimac_desc d50200 390
     drp_param d50600 130
     drp_desc d50780 140

- The last block is ``drp_desc``. Its end address is the total memory size used by the model:

  ``d50780`` (start address) + ``140`` (size) = ``d508c0`` (hexadecimal), that is, about 13.3 MB.

- The total memory size must fit in the DRP-AI memory area that the DRP-AI driver reserves on the board (``area_end`` in the log below).
  The default RZ/V2H RDK device tree reserves 512 MB (``0x20000000``) at ``0x240000000``.
  The memory used by the DRP-AI pre-processing runtime objects (``preprocess/addr_map.txt``) must also fit in this area.
  For example, the 1024 x 1024 YOLOv8l chess pieces model uses about 494 MB and its pre-processing about 56 MB, so it needs a larger area (see :ref:`sample_app_queens_hand`).

.. note::

   To run several models in one application, load each model at a different start address in the DRP-AI memory area, and align each start address to 16 MB (``0x1000000``).
   ``rzv_model`` places the models in this way: the memory size of each model, calculated from ``addr_map.txt``, is rounded up to 16 MB.
   The ``analog_meter_reader`` application of RUHMI MPU DRP-AI3 also runs two models in one process.

   A second model loaded directly at the end address of the first model (64-byte aligned) fails with ``DRPAI_SET_ADRCONV (object region) failed``.

.. note::

   The DRP-AI runtime of RUHMI MPU DRP-AI3 reads ``addr_map.txt`` and calculates the memory size of the model in the same way.
   It prints the memory region of the model when it loads the model, for example, for ``resnet18``:

   .. code-block:: text

      [INFO ][DrpAiRuntimeWrapper] object region: start=0x240000000 size=0xd508c0 (end=0x240d508c0), area_end=0x260000000

   For more information about the DRP-AI runtime, see `DRP-AI Runtime Wrapper <https://github.com/renesas/ruhmi-mpu-drp-ai3/blob/Release-2026-11-30/docs/Runtime_Wrap.md>`_.

Copy the Model Files to the Board
"""""""""""""""""""""""""""""""""

Copy the whole output directory to the board, to the path where the application expects it, usually next to the application binary.
The model directory name is set in the application source code, so do not rename it unless you also change the application.

For a complete example with ``tutorial_app``, see Step 5 of :ref:`how_to_compile_sample_model`.
For the camera sample applications, the RUHMI MPU DRP-AI3 documentation of each application lists the files to copy (see :ref:`build_ruhmi_applications`).

To check the accuracy and the performance of the deployed model on the board, see :ref:`Validate and Profile Compiled Models <drp_ai_deployment>`.
