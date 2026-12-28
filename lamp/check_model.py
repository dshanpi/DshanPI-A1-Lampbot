"""Run a synthetic frame on the RK3576 NPU. No camera, lamp or servo access."""
from pathlib import Path
import numpy as np
from rknnlite.api import RKNNLite

def main():
    model = RKNNLite()
    try:
        path = Path(__file__).with_name('yolov8_pose.rknn')
        if model.load_rknn(str(path)) or model.init_runtime(core_mask=RKNNLite.NPU_CORE_0_1):
            raise RuntimeError('RK3576 模型或运行库初始化失败')
        outputs = model.inference(inputs=[np.zeros((1,640,640,3), dtype=np.uint8)])
        expected = [(1,65,80,80),(1,65,40,40),(1,65,20,20),(1,17,3,8400)]
        actual = [v.shape for v in outputs]
        if actual != expected: raise ValueError(f'模型输出不匹配：{actual}')
        print('NPU OK',actual)
    finally:
        model.release()

if __name__ == '__main__': main()
