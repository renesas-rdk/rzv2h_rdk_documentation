DRP-AI
------

DRP-AI is the AI accelerator of the RZ/V2H.
To run an AI model on it, you compile the model with RUHMI MPU DRP-AI3 on your host PC, and then copy the compiled model files and an application to the RZ/V2H RDK board.

This section explains what DRP-AI is and guides you through compiling and running AI models on it.

**Workflow**

All the pages in this section follow the same four steps.
Steps 1 to 3 run in a Docker container on your host PC, and step 4 runs on the board.

#. **Set up RUHMI MPU DRP-AI3** in the Renesas RDK Docker container and install the DRP-AI Translator.
   You do this only once.
#. **Compile** an ONNX model into DRP-AI model files.
   The compilation quantizes the model to INT8 and also compiles the DRP-AI pre-processing (resize, color conversion, and normalization of the camera image).
#. **Build** an application that loads the model files with the DRP-AI runtime, in the same Docker container.
#. **Copy** the application and the model files to the board, and run the application.
   The Ubuntu image for the RZ/V2H RDK already includes the DRP-AI driver (``/dev/drpai0``), so you do not need to install anything on the board.

If you train your own model, export it to ONNX first.
The `Model list for RZ/V2H <https://github.com/renesas/ruhmi-mpu-drp-ai3/blob/Release-2026-11-30/docs/model_list/Model_List_V2H.md>`_ lists the models that Renesas has verified and explains how to export each of them to ONNX.
To make a model faster, you can optionally prune it before compiling it with the `DRP-AI Extension Package <https://github.com/renesas/ruhmi-mpu-drp-ai3/blob/Release-2026-11-30/pruning/README.md>`_.

**Which page do I need?**

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - I want to ...
     - Read
   * - Understand what DRP-AI is
     - :ref:`drp_ai_overview`
   * - Prepare my host PC (required for every task below)
     - :ref:`byom_ruhmi_setup`
   * - Try the whole flow once with a known-good model
     - :ref:`how_to_compile_sample_model`
   * - Compile my own model for a camera application
     - :ref:`how_to_compile_your_own_model`
   * - Know which files to copy to the board, or whether my model fits in the DRP-AI memory
     - :ref:`how_to_deploy_model_files`
   * - Build and run the RUHMI MPU DRP-AI3 camera sample applications
     - :ref:`build_ruhmi_applications`
   * - Compile the hand detection and hand landmark models of the sample applications
     - :ref:`hand_model_compilation`

.. seealso::

   - `RUHMI MPU DRP-AI3 <https://github.com/renesas/ruhmi-mpu-drp-ai3/tree/Release-2026-11-30>`_: The Renesas AI model compiler and DRP-AI runtime for the RZ/V2H.
     The pages in this section use release ``Release-2026-11-30``, which is included in the Docker container.
   - `RUHMI Framework <https://www.renesas.com/en/software-tool/ruhmi-framework>`_: Overview of the Renesas RUHMI AI framework.
   - `DRP-AI Translator i8 <https://www.renesas.com/en/software-tool/drp-ai-translator-i8#documents>`_: The tool that RUHMI MPU DRP-AI3 uses to convert models into DRP-AI model files.

.. toctree::
   :maxdepth: 3

   what_is_drp_ai
   compile_tutorials/setup_ruhmi_environment
   compile_tutorials/how_to_compile_sample_model
   compile_tutorials/how_to_compile_your_own_model
   compile_tutorials/how_to_deploy_model_files
   compile_tutorials/build_ruhmi_applications
   model_compilation_tutorials/model_compilation_tutorials
   model_validation/drp_ai_deployment
