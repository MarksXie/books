"""
具身策略状态与动作归一化 / 反归一化器 (ActionStateNormalizer)
解决 90% 新手真机部署翻车第一杀手：“训练用归一化动作，部署忘反归一化或上下界写错导致机械臂抽搐撞机”！
支持将统计量导出为跨语言通用的纯 JSON 与键值配置片段，供 C++17 实时部署引擎直接读取。
"""

from __future__ import annotations

import json
import pathlib
import numpy as np


class ActionStateNormalizer:
    """支持 Min-Max (映射至 [-1, 1]) 与 Gaussian (零均值单位方差) 两种工业主流归一化模式。"""

    def __init__(self, mode: str = "minmax", eps: float = 1e-6) -> None:
        if mode not in ("minmax", "gaussian"):
            raise ValueError(f"不支持的归一化模式: {mode}，仅允许 'minmax' 或 'gaussian'")
        self.mode = mode
        self.eps = eps
        self.fitted = False

        self.state_min = np.zeros(1, dtype=np.float64)
        self.state_max = np.ones(1, dtype=np.float64)
        self.state_mean = np.zeros(1, dtype=np.float64)
        self.state_std = np.ones(1, dtype=np.float64)

        self.action_min = np.zeros(1, dtype=np.float64)
        self.action_max = np.ones(1, dtype=np.float64)
        self.action_mean = np.zeros(1, dtype=np.float64)
        self.action_std = np.ones(1, dtype=np.float64)

    def fit(self, states: np.ndarray, actions: np.ndarray) -> "ActionStateNormalizer":
        """根据离线数据集 (N, D_s) 与 (N, D_a) 拟合统计量，自动保护常数维度防止除零。"""
        s = np.asarray(states, dtype=np.float64).reshape(-1, states.shape[-1])
        a = np.asarray(actions, dtype=np.float64).reshape(-1, actions.shape[-1])

        self.state_min = s.min(axis=0)
        self.state_max = np.maximum(s.max(axis=0), self.state_min + self.eps)
        self.state_mean = s.mean(axis=0)
        self.state_std = np.maximum(s.std(axis=0), self.eps)

        self.action_min = a.min(axis=0)
        self.action_max = np.maximum(a.max(axis=0), self.action_min + self.eps)
        self.action_mean = a.mean(axis=0)
        self.action_std = np.maximum(a.std(axis=0), self.eps)

        self.fitted = True
        return self

    def normalize_state(self, state: np.ndarray) -> np.ndarray:
        assert self.fitted, "请先调用 fit() 或 load() 加载统计量！"
        x = np.asarray(state, dtype=np.float64)
        if self.mode == "minmax":
            span = np.maximum(self.state_max - self.state_min, self.eps)
            return 2.0 * (x - self.state_min) / span - 1.0
        return (x - self.state_mean) / self.state_std

    def normalize_action(self, action: np.ndarray) -> np.ndarray:
        assert self.fitted, "请先调用 fit() 或 load() 加载统计量！"
        x = np.asarray(action, dtype=np.float64)
        if self.mode == "minmax":
            span = np.maximum(self.action_max - self.action_min, self.eps)
            return 2.0 * (x - self.action_min) / span - 1.0
        return (x - self.action_mean) / self.action_std

    def unnormalize_action(self, norm_action: np.ndarray) -> np.ndarray:
        """将神经网络输出的归一化动作还原为真实物理弧度/米单位！"""
        assert self.fitted, "请先调用 fit() 或 load() 加载统计量！"
        y = np.asarray(norm_action, dtype=np.float64)
        if self.mode == "minmax":
            y_clipped = np.clip(y, -1.0, 1.0)
            span = self.action_max - self.action_min
            return 0.5 * (y_clipped + 1.0) * span + self.action_min
        return y * self.action_std + self.action_mean

    def save(self, path: str | pathlib.Path) -> None:
        assert self.fitted, "尚未拟合统计量，无法保存！"
        payload = {
            "mode": self.mode,
            "eps": self.eps,
            "state_min": self.state_min.tolist(),
            "state_max": self.state_max.tolist(),
            "state_mean": self.state_mean.tolist(),
            "state_std": self.state_std.tolist(),
            "action_min": self.action_min.tolist(),
            "action_max": self.action_max.tolist(),
            "action_mean": self.action_mean.tolist(),
            "action_std": self.action_std.tolist(),
        }
        p = pathlib.Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(payload, indent=2), encoding="utf-8")

    @classmethod
    def load(cls, path: str | pathlib.Path) -> "ActionStateNormalizer":
        payload = json.loads(pathlib.Path(path).read_text(encoding="utf-8"))
        obj = cls(mode=payload["mode"], eps=float(payload.get("eps", 1e-6)))
        obj.state_min = np.array(payload["state_min"], dtype=np.float64)
        obj.state_max = np.array(payload["state_max"], dtype=np.float64)
        obj.state_mean = np.array(payload["state_mean"], dtype=np.float64)
        obj.state_std = np.array(payload["state_std"], dtype=np.float64)
        obj.action_min = np.array(payload["action_min"], dtype=np.float64)
        obj.action_max = np.array(payload["action_max"], dtype=np.float64)
        obj.action_mean = np.array(payload["action_mean"], dtype=np.float64)
        obj.action_std = np.array(payload["action_std"], dtype=np.float64)
        obj.fitted = True
        return obj

    def to_cpp_cfg_lines(self) -> str:
        """生成可直接粘贴进 deploy_cpp/config/robot_so100.cfg 的反归一化参数行。"""
        assert self.fitted
        if self.mode == "minmax":
            scale = 0.5 * (self.action_max - self.action_min)
            offset = 0.5 * (self.action_max + self.action_min)
        else:
            scale = self.action_std
            offset = self.action_mean
        scale_str = ", ".join(f"{v:.6f}" for v in scale)
        offset_str = ", ".join(f"{v:.6f}" for v in offset)
        return f"action_scale = {scale_str}\naction_offset = {offset_str}\n"
