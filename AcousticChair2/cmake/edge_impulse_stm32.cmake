# Bare-metal STM32 + GCC integration helper for the *exported* MCU C++ Library.
# Place the ZIP's content (edge-impulse-sdk, model-parameters, tflite-model)
# inside AcousticChair2/third_party/edge_impulse/.
# This is NOT the Zephyr CMakeLists.txt from the SDK ZIP.

function(edge_impulse_stm32_attach target)
    if(NOT TARGET ${target})
        message(FATAL_ERROR "Missing target ${target}; call after add_executable().")
    endif()

    set(EI_ROOT "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/../third_party/edge_impulse")
    set(EI_SDK "${EI_ROOT}/edge-impulse-sdk")
    if(NOT EXISTS "${EI_ROOT}/model-parameters/model_metadata.h")
        message(FATAL_ERROR "Unzip Edge Impulse MCU C++ Library into ${EI_ROOT}")
    endif()

    # Mirror the source categories used by the SDK's ARM Zephyr reference,
    # but exclude all Zephyr and other-platform porting files.
    file(GLOB_RECURSE EI_CPP CONFIGURE_DEPENDS
        "${EI_SDK}/classifier/*.cpp"
        "${EI_SDK}/dsp/*.cpp"
        "${EI_SDK}/tensorflow/*.cpp"
        "${EI_SDK}/tensorflow/*.cc"
    )
    file(GLOB_RECURSE EI_CMSIS_NN CONFIGURE_DEPENDS
        "${EI_SDK}/CMSIS/NN/Source/*.c")

    set(EI_DSP_C "")
    foreach(dir IN ITEMS
        TransformFunctions CommonTables BasicMathFunctions
        ComplexMathFunctions FastMathFunctions SupportFunctions
        MatrixFunctions StatisticsFunctions)
        file(GLOB_RECURSE category_sources CONFIGURE_DEPENDS
            "${EI_SDK}/CMSIS/DSP/Source/${dir}/*.c")
        list(APPEND EI_DSP_C ${category_sources})
    endforeach()

    target_sources(${target} PRIVATE
        ${EI_CPP} ${EI_DSP_C} ${EI_CMSIS_NN}
        "${EI_SDK}/tensorflow/lite/c/common.c"
        "${EI_SDK}/porting/stm32-cubeai/ei_classifier_porting.cpp"
        "${EI_ROOT}/tflite-model/tflite_learn_1138618_17_compiled.cpp"
        "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/../hw/src/snore_detector.cpp"
    )
    target_include_directories(${target} PRIVATE
        "${EI_ROOT}"
        "${EI_SDK}"
        "${EI_SDK}/CMSIS/Core/Include"
        "${EI_SDK}/CMSIS/DSP/Include"
        "${EI_SDK}/CMSIS/NN/Include"
        "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/../hw/inc"
    )
    target_compile_definitions(${target} PRIVATE
        EI_PORTING_STM32_CUBEAI=1
        EI_CLASSIFIER_TFLITE_ENABLE_CMSIS_NN=1
        ARM_MATH_CM4
    )

    # The metadata default is 4 slices/window (12000 PCM samples per slice).
    # If SRAM is insufficient, EXPERIMENT with 16 or 32 slices by adding:
    # target_compile_definitions(${target} PRIVATE
    #     EI_CLASSIFIER_SLICES_PER_MODEL_WINDOW=32)
    # Only do so after evaluating feature equivalence, model accuracy, and timing.
    # 16 slices -> 3000 samples (62.5 ms) per slice. Used for timing benchmark.
    target_compile_definitions(${target} PRIVATE
        EI_CLASSIFIER_SLICES_PER_MODEL_WINDOW=16)

    # Static TFLite (EON) tensor arena in SRAM2 instead of the heap.
    # See the .ram2 section in STM32L432xx_FLASH.ld.
    target_compile_definitions(${target} PRIVATE
        EI_CLASSIFIER_ALLOCATION_STATIC=1
        EI_TENSOR_ARENA_LOCATION=.ram2)

    # Local SDK patch (ei_run_dsp.h + ei_run_classifier.h): normalize MFE
    # features once per slice instead of copying + normalizing the whole
    # 1 s window (15.8 KB heap) on every continuous inference.
    # Re-apply the patch if the Edge Impulse library is re-exported.
    target_compile_definitions(${target} PRIVATE
        EI_CLASSIFIER_MFE_NORMALIZE_PER_SLICE=1)
endfunction()