# rm_rune

能量机关识别和预测 ROS 2 功能包。沿用 [QD_Vision2026](https://github.com/NOMANE-0/QD_Vision2026) 中源自 FYT 视觉 24 赛季的实现。

[识别节点](rune_detector/README.md)提取五个关键点，[解算节点](rune_solver/README.md)进行三维定位、滤波和角度曲线拟合。相较 QD_Vision2026，这些算法没有变化。[当前配置](../rm_bringup/config/launch_params.yaml)为 `rune: false`，不启动这两个节点；装甲板的 `top2` 判定不参与打符预测。

## 原项目维护者及开源许可证

Maintainer : Chengfu Zou,  chengfuzou@outlook.com

```
Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
```
