"""把已有的车体、装甲 ONNX 模型转换为当前机器可用的 TensorRT 引擎。

从 mas_radar_vision 运行 python -m tools.models.onnx2engine。需要可用的 NVIDIA GPU 与 TensorRT 环境。
脚本读取 models/car.onnx 和 models/armor.onnx，在同一目录写入同名 .engine。
重新生成会覆盖同名引擎。类别名称仍由视觉端从对应的 ONNX 元数据读取。

export_engine() 的 file 是去掉扩展名的路径，workspace 以 GiB 为单位。
设备支持快速 FP16 且启用 half 时，构建器可使用 FP16。
"""

from radar.config import PROJECT_DIR
from third_party.yolov5 import add_import_path

add_import_path()

from utils.general import LOGGER, check_version, colorstr


def export_engine( file, half, workspace=4, verbose=False, prefix=colorstr('TensorRT:')):
    # ===== 1. 读入文件路径和 TensorRT 环境 =====
    # YOLOv5 TensorRT export https://developer.nvidia.com/tensorrt
    import tensorrt as trt

    check_version(trt.__version__, '8.0.0', hard=True)  # require tensorrt>=8.0.0

    onnx = file + '.onnx'

    LOGGER.info(f'\n{prefix} starting export with TensorRT {trt.__version__}...')
    # assert onnx.exists(), f'failed to export ONNX file: {onnx}'
    f      = file + '.engine'  # TensorRT engine file
    logger = trt.Logger(trt.Logger.INFO)
    if verbose:
        logger.min_severity = trt.Logger.Severity.VERBOSE

    # ===== 2. 解析 ONNX 网络，记录模型输入和输出 =====
    builder = trt.Builder(logger)
    config  = builder.create_builder_config()
    # config.max_workspace_size = workspace * 1 << 30
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, workspace << 30)  # fix TRT 8.4 deprecation notice

    flag    = (1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH))
    network = builder.create_network(flag)
    parser  = trt.OnnxParser(network, logger)
    if not parser.parse_from_file(str(onnx)):
        raise RuntimeError(f'failed to load ONNX file: {onnx}')

    # ===== 2.1 输出网络输入和输出的尺寸与类型 =====
    inputs  = [network.get_input(i) for i in range(network.num_inputs)]
    outputs = [network.get_output(i) for i in range(network.num_outputs)]
    for inp in inputs:
        LOGGER.info(f'{prefix} input "{inp.name}" with shape{inp.shape} {inp.dtype}')
    for out in outputs:
        LOGGER.info(f'{prefix} output "{out.name}" with shape{out.shape} {out.dtype}')


    # ===== 3. 选择构建精度并写出引擎 =====
    LOGGER.info(f'{prefix} building FP{16 if builder.platform_has_fast_fp16 and half else 32} engine as {f}')
    if builder.platform_has_fast_fp16 and half:
        config.set_flag(trt.BuilderFlag.FP16)
    '''
    engine_bytes = self.builder.build_serialized_network(self.network, self.config)
    if engine_bytes is None:
        log.error("Failed to create engine")
        sys.exit(1)
    '''

    # ===== 3.1 构建引擎并写入同名文件 =====
    with builder.build_serialized_network(network, config) as engine, open(f, 'wb') as t:
        t.write(engine)
    return f, None


if __name__ == '__main__':
    weights = PROJECT_DIR / 'models'
    export_engine(str(weights / 'armor'), half=True)
    export_engine(str(weights / 'car'), half=True)
