import numpy as np
import tritonclient.http as httpclient
import tritonclient.grpc as grpcclient
from tritonclient.utils import np_to_triton_dtype

# ================== 协议适配层 ==================
class TritonInferenceClient:
    def __init__(self, model_name, address, output_names, use_grpc=True):
        """初始化Triton客户端
        
        :param model_name: 模型名称
        :param address: 服务器地址 (gRPC格式为 ip:port，HTTP格式为 ip:port)
        :param output_names: 输出层名称列表
        :param use_grpc: 是否使用gRPC协议 (默认True)
        """
        self.model_name = model_name
        self.output_names = output_names
        self.use_grpc = use_grpc
        
        # 创建协议客户端
        self.client = self._create_client(address)
        
    def _create_client(self, address):
        """根据协议类型创建客户端"""
        if self.use_grpc:
            return grpcclient.InferenceServerClient(address)
        else:
            return httpclient.InferenceServerClient(address)

    def _build_inputs(self, inputs_dict):
        """构建协议相关的输入对象"""
        if self.use_grpc:
            return [
                grpcclient.InferInput(name, data.shape, np_to_triton_dtype(data.dtype))
                for name, data in inputs_dict.items()
            ]
        else:
            return [
                httpclient.InferInput(name, data.shape, np_to_triton_dtype(data.dtype))
                for name, data in inputs_dict.items()
            ]

    def _build_outputs(self):
        """构建协议相关的输出请求"""
        if self.use_grpc:
            return [grpcclient.InferRequestedOutput(name) for name in self.output_names]
        else:
            return [httpclient.InferRequestedOutput(name) for name in self.output_names]

    def _parse_response(self, response):
        """解析不同协议的响应"""
        return {name: response.as_numpy(name) for name in self.output_names}

    # ================== 核心逻辑 ==================
    def infer(self, inputs):
        """执行推理请求
        
        :param inputs: 输入数据字典 {输入层名称: numpy数组}
        :return: 输出结果字典 {输出层名称: numpy数组}
        """
        # 准备输入数据
        triton_inputs = self._build_inputs(inputs)
        for input_obj in triton_inputs:
            input_name = input_obj.name()
            input_obj.set_data_from_numpy(inputs[input_name])

        # 发送推理请求
        response = self.client.infer(
            model_name=self.model_name,
            inputs=triton_inputs,
            outputs=self._build_outputs(),
        )
        return self._parse_response(response)
