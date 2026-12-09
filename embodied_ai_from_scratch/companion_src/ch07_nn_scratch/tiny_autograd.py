"""
第 7 章：零黑盒纯 NumPy 动态计算图自动求导引擎 (tiny_autograd.py)

核心特性：
  1. 约 200 行纯 NumPy 白盒实现类似 PyTorch 的动态图 Tensor 类；
  2. 完整支持加法 (+)、广播加法逆向约减、减法 (-)、逐元素乘 (*)、矩阵乘法 (@ / matmul)、
     非线性激活 relu() / tanh()、归约算子 sum() / mean() 以及均方误差损失 mse_loss()；
  3. 基于深度优先搜索 (DFS) 的逆拓扑排序 backward() 自动反向传播；
  4. 内置中心有限差分数值梯度自动对拍校验，严格断言解析梯度与数值梯度最大误差 < 1e-6。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Callable

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


def _unbroadcast(grad: np.ndarray, target_shape: tuple[int, ...]) -> np.ndarray:
    """将前向广播扩展后的梯度张量沿被广播的维度求和还原，严格匹配原叶节点形状。"""
    if grad.shape == target_shape:
        return grad
    ndim_diff = grad.ndim - len(target_shape)
    if ndim_diff > 0:
        grad = grad.sum(axis=tuple(range(ndim_diff)))
    reduce_axes = tuple(
        i for i, (g_dim, t_dim) in enumerate(zip(grad.shape, target_shape)) if t_dim == 1 and g_dim > 1
    )
    if reduce_axes:
        grad = grad.sum(axis=reduce_axes, keepdims=True)
    return grad.reshape(target_shape)


class Tensor:
    """支持动态构建有向无环计算图 (DAG) 与自动反向传播的轻量多维张量。"""

    def __init__(
        self,
        data: np.ndarray | list | float,
        requires_grad: bool = False,
        _children: tuple["Tensor", ...] = (),
        _op: str = "",
    ) -> None:
        self.data = np.asarray(data, dtype=np.float64)
        self.requires_grad = requires_grad
        self.grad = np.zeros_like(self.data, dtype=np.float64)
        self._prev = set(_children)
        self._op = _op
        self._backward: Callable[[], None] = lambda: None

    @property
    def shape(self) -> tuple[int, ...]:
        return self.data.shape

    def zero_grad(self) -> None:
        self.grad.fill(0.0)

    def __repr__(self) -> str:
        return f"Tensor(shape={self.shape}, op='{self._op}', requires_grad={self.requires_grad})"

    @staticmethod
    def _ensure(other: "Tensor | np.ndarray | float") -> "Tensor":
        return other if isinstance(other, Tensor) else Tensor(other, requires_grad=False)

    def __add__(self, other: "Tensor | np.ndarray | float") -> "Tensor":
        other_t = self._ensure(other)
        out = Tensor(
            self.data + other_t.data,
            requires_grad=self.requires_grad or other_t.requires_grad,
            _children=(self, other_t),
            _op="add",
        )

        def _backward() -> None:
            if self.requires_grad:
                self.grad += _unbroadcast(out.grad, self.shape)
            if other_t.requires_grad:
                other_t.grad += _unbroadcast(out.grad, other_t.shape)

        out._backward = _backward
        return out

    def __radd__(self, other: "Tensor | np.ndarray | float") -> "Tensor":
        return self.__add__(other)

    def __neg__(self) -> "Tensor":
        return self * (-1.0)

    def __sub__(self, other: "Tensor | np.ndarray | float") -> "Tensor":
        return self + (-self._ensure(other))

    def __rsub__(self, other: "Tensor | np.ndarray | float") -> "Tensor":
        return self._ensure(other) + (-self)

    def __mul__(self, other: "Tensor | np.ndarray | float") -> "Tensor":
        other_t = self._ensure(other)
        out = Tensor(
            self.data * other_t.data,
            requires_grad=self.requires_grad or other_t.requires_grad,
            _children=(self, other_t),
            _op="mul",
        )

        def _backward() -> None:
            if self.requires_grad:
                self.grad += _unbroadcast(other_t.data * out.grad, self.shape)
            if other_t.requires_grad:
                other_t.grad += _unbroadcast(self.data * out.grad, other_t.shape)

        out._backward = _backward
        return out

    def __rmul__(self, other: "Tensor | np.ndarray | float") -> "Tensor":
        return self.__mul__(other)

    def matmul(self, other: "Tensor") -> "Tensor":
        """二维或批量矩阵乘法 C = A @ B，反向公式: dA = dC @ B^T, dB = A^T @ dC。"""
        other_t = self._ensure(other)
        out = Tensor(
            self.data @ other_t.data,
            requires_grad=self.requires_grad or other_t.requires_grad,
            _children=(self, other_t),
            _op="matmul",
        )

        def _backward() -> None:
            if self.requires_grad:
                grad_a = out.grad @ np.swapaxes(other_t.data, -1, -2)
                self.grad += _unbroadcast(grad_a, self.shape)
            if other_t.requires_grad:
                grad_b = np.swapaxes(self.data, -1, -2) @ out.grad
                other_t.grad += _unbroadcast(grad_b, other_t.shape)

        out._backward = _backward
        return out

    def __matmul__(self, other: "Tensor") -> "Tensor":
        return self.matmul(other)

    def relu(self) -> "Tensor":
        mask = self.data > 0.0
        out = Tensor(
            np.where(mask, self.data, 0.0),
            requires_grad=self.requires_grad,
            _children=(self,),
            _op="relu",
        )

        def _backward() -> None:
            if self.requires_grad:
                self.grad += mask.astype(np.float64) * out.grad

        out._backward = _backward
        return out

    def tanh(self) -> "Tensor":
        t = np.tanh(self.data)
        out = Tensor(t, requires_grad=self.requires_grad, _children=(self,), _op="tanh")

        def _backward() -> None:
            if self.requires_grad:
                self.grad += (1.0 - t * t) * out.grad

        out._backward = _backward
        return out

    def sum(self, axis: int | tuple[int, ...] | None = None, keepdims: bool = False) -> "Tensor":
        out = Tensor(
            self.data.sum(axis=axis, keepdims=keepdims),
            requires_grad=self.requires_grad,
            _children=(self,),
            _op="sum",
        )

        def _backward() -> None:
            if self.requires_grad:
                g = out.grad
                if axis is not None and not keepdims:
                    axes = (axis,) if isinstance(axis, int) else axis
                    g = np.expand_dims(g, axis=axes)
                self.grad += np.broadcast_to(g, self.shape)

        out._backward = _backward
        return out

    def mean(self, axis: int | tuple[int, ...] | None = None, keepdims: bool = False) -> "Tensor":
        out_data = self.data.mean(axis=axis, keepdims=keepdims)
        count = self.data.size / max(out_data.size, 1)
        return self.sum(axis=axis, keepdims=keepdims) * (1.0 / count)

    def backward(self) -> None:
        """DFS 构建有向无环图拓扑序，并按逆拓扑序依次触发局部链式求导闭包。"""
        topo: list[Tensor] = []
        visited: set[Tensor] = set()

        def build_topo(node: Tensor) -> None:
            if node not in visited:
                visited.add(node)
                for child in node._prev:
                    build_topo(child)
                topo.append(node)

        build_topo(self)
        self.grad = np.ones_like(self.data, dtype=np.float64)
        for node in reversed(topo):
            node._backward()


def mse_loss(pred: Tensor, target: Tensor | np.ndarray) -> Tensor:
    """均方误差损失: L = mean((pred - target)^2)。"""
    diff = pred - target
    return (diff * diff).mean()


def verify_against_finite_difference(eps: float = 1e-6, tol: float = 1e-6) -> None:
    """中心有限差分数值梯度对拍校验：覆盖广播加、逐元素乘、矩阵乘、ReLU、Tanh、Sum/Mean 与 MSE。"""
    rng = np.random.default_rng(42)
    x_np = rng.normal(0.0, 0.8, size=(5, 4))
    y_np = rng.normal(0.0, 0.8, size=(5, 3))

    w1 = Tensor(rng.normal(0.0, 0.5, size=(4, 6)), requires_grad=True)
    b1 = Tensor(rng.normal(0.0, 0.2, size=(1, 6)), requires_grad=True)
    scale = Tensor(rng.uniform(0.5, 1.5, size=(1, 6)), requires_grad=True)
    w2 = Tensor(rng.normal(0.0, 0.5, size=(6, 3)), requires_grad=True)
    b2 = Tensor(rng.normal(0.0, 0.2, size=(3,)), requires_grad=True)
    params = [("W1", w1), ("b1_broadcast", b1), ("scale_mul", scale), ("W2", w2), ("b2_1d", b2)]

    def forward_loss() -> Tensor:
        x = Tensor(x_np)
        h1 = ((x @ w1) + b1).relu() * scale
        h2 = (h1 @ w2 + b2).tanh()
        reg = (w1 * w1).sum() * 0.01
        return mse_loss(h2, y_np) + reg

    for _, p in params:
        p.zero_grad()
    loss = forward_loss()
    loss.backward()

    print("=== [CH07 TinyAutograd] 解析梯度 vs. 中心有限差分数值梯度对拍 ===")
    print(f"前向复合损失值 Loss = {float(loss.data):.8f}")
    max_global_err = 0.0
    for name, p in params:
        analytic_g = p.grad.copy()
        numeric_g = np.zeros_like(p.data)
        it = np.nditer(p.data, flags=["multi_index"], op_flags=["readwrite"])
        while not it.finished:
            idx = it.multi_index
            orig = p.data[idx]
            p.data[idx] = orig + eps
            loss_plus = float(forward_loss().data)
            p.data[idx] = orig - eps
            loss_minus = float(forward_loss().data)
            p.data[idx] = orig
            numeric_g[idx] = (loss_plus - loss_minus) / (2.0 * eps)
            it.iternext()

        err = float(np.max(np.abs(analytic_g - numeric_g)))
        max_global_err = max(max_global_err, err)
        print(f"  参数 {name:<14s} | shape={str(p.shape):<8s} | 最大绝对梯度误差 = {err:.3e}")
        assert err < tol, f"参数 {name} 梯度对拍失败: {err} >= {tol}"

    print(f"[PASSED] 全部算子梯度校验通过！全局最大绝对误差 {max_global_err:.3e} < {tol:.1e}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="纯 NumPy 动态图自动求导引擎数值梯度对拍")
    parser.add_argument("--quick", action="store_true", help="快速冒烟测试模式")
    _ = parser.parse_args()
    verify_against_finite_difference()
