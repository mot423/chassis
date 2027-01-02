#!/usr/bin/env python3
"""EmberProbe 无线 DAPLink 桥接模块（基于官方 EmberProbe MCP stdio 协议）。

所有读/写均严格通过 EmberProbe 扩展生成的官方 MCP 服务器（`emberprobe-mcp`）执行：
- 兼容 EmberProbe >= 0.9.6（Agent Skills 已退役，统一走 MCP），绝不启动竞争 OpenOCD 进程；
- 维持长连接 stdio JSON-RPC 会话并带超时保护与断线自动重建，轮询与切片拉取无重复冷启动开销；
- 写 RAM 严格保留 EmberProbe 两步确认流（未开启侧边栏免确认时返回 confirmationRequired 计划由用户确认）；
- 无线拉取 CCMRAM 录包采用半开切片 `[idx:end)` 与自适应降档（128 -> 64 -> 32 -> 16 -> 8 帧/片），实时回调进度。
"""

from __future__ import annotations

import atexit
import json
import os
from pathlib import Path
import queue
import shutil
import subprocess
import sys
import threading
from typing import Any, Callable

import chassis_power_id as pid_tool

ROOT = Path(__file__).resolve().parents[1]
EXTENSION_IDS = ("bakesheep.emberprobe", "BakeSheep.emberprobe")

LIVE_WATCH_VARS = [
    "chassis_power_id_live.p_cap_w",
    "chassis_power_id_live.p_model_w",
    "chassis_power_id_live.p_err_w",
    "chassis_power_id_live.cap_hz_est",
    "chassis_power_id_live.progress_pct",
]


class EmberProbeError(RuntimeError):
    def __init__(self, message: str, diagnostic: dict[str, Any] | None = None):
        super().__init__(message)
        self.diagnostic = diagnostic or {}

    @property
    def error_info(self) -> dict[str, Any]:
        err = self.diagnostic.get("error") if isinstance(self.diagnostic, dict) else None
        return err if isinstance(err, dict) else {}

    @property
    def code(self) -> str:
        return str(self.error_info.get("code") or "EMBERPROBE_ERROR")

    @property
    def likely_cause(self) -> str:
        return str(self.error_info.get("likelyCause") or "")

    @property
    def suggested_actions(self) -> list[str]:
        acts = self.error_info.get("suggestedActions")
        return [str(a) for a in acts] if isinstance(acts, list) else []

    @property
    def retryable(self) -> bool:
        val = self.error_info.get("retryable")
        return True if val is None else bool(val)

    def to_payload(self) -> dict[str, Any]:
        return {
            "error": str(self),
            "code": self.code,
            "likelyCause": self.likely_cause,
            "suggestedActions": self.suggested_actions,
            "retryable": self.retryable,
            "diagnostic": self.diagnostic,
        }


def _make_diagnostic(
    code: str,
    message: str,
    likely_cause: str,
    suggested_actions: list[str],
    retryable: bool = True,
    details: dict[str, Any] | None = None,
) -> dict[str, Any]:
    return {
        "ok": False,
        "type": "diagnostic",
        "error": {
            "code": code,
            "category": "mcp_client",
            "stage": "transport",
            "message": message,
            "likelyCause": likely_cause,
            "retryable": retryable,
            "suggestedActions": suggested_actions,
            "details": details or {},
        },
    }


def _candidate_mcp_dirs() -> list[Path]:
    home = Path.home()
    bases: list[Path] = []
    if sys.platform == "win32":
        appdata = os.environ.get("APPDATA")
        bases.append(Path(appdata) if appdata else home / "AppData" / "Roaming")
    elif sys.platform == "darwin":
        bases.append(home / "Library" / "Application Support")
    else:
        xdg = os.environ.get("XDG_CONFIG_HOME")
        bases.append(Path(xdg) if xdg else home / ".config")

    dirs: list[Path] = []
    for base in bases:
        try:
            for entry in base.iterdir():
                if not entry.is_dir():
                    continue
                for ext_id in EXTENSION_IDS:
                    dirs.append(entry / "User" / "globalStorage" / ext_id / "mcp")
        except OSError:
            pass

    # Remote-SSH / WSL / VS Code Server globalStorage 目录
    try:
        for entry in home.iterdir():
            if entry.is_dir() and entry.name.startswith(".") and "-server" in entry.name:
                for ext_id in EXTENSION_IDS:
                    dirs.append(entry / "data" / "User" / "globalStorage" / ext_id / "mcp")
    except OSError:
        pass
    return dirs


def find_mcp_command() -> list[str]:
    """定位官方 EmberProbe MCP 启动命令。支持 EMBERPROBE_MCP_PATH 覆盖。"""
    override = os.environ.get("EMBERPROBE_MCP_PATH", "").strip()
    if override:
        p = Path(override).expanduser()
        if not p.exists():
            raise EmberProbeError(
                f"环境变量 EMBERPROBE_MCP_PATH 指向的路径不存在: {p}",
                _make_diagnostic(
                    "MCP_LAUNCHER_NOT_FOUND",
                    f"EMBERPROBE_MCP_PATH not found: {p}",
                    "指定的 EmberProbe MCP 启动器路径不存在。",
                    ["检查环境变量 EMBERPROBE_MCP_PATH，或取消设置以启用自动探测。"],
                    retryable=False,
                ),
            )
        if p.suffix.lower() == ".js":
            node = shutil.which("node") or "node"
            return [node, str(p)]
        return [str(p)]

    wrapper_names = ("emberprobe-mcp.cmd", "emberprobe-mcp.exe", "emberprobe-mcp") if sys.platform == "win32" else ("emberprobe-mcp",)
    candidates: list[tuple[float, list[str]]] = []
    for mcp_dir in _candidate_mcp_dirs():
        if not mcp_dir.is_dir():
            continue
        found_wrapper = False
        for name in wrapper_names:
            w = mcp_dir / name
            if w.is_file():
                try:
                    mtime = w.stat().st_mtime
                except OSError:
                    mtime = 0.0
                candidates.append((mtime, [str(w)]))
                found_wrapper = True
                break
        if not found_wrapper:
            js = mcp_dir / "emberprobe-mcp.js"
            if js.is_file():
                node = shutil.which("node") or "node"
                try:
                    mtime = js.stat().st_mtime
                except OSError:
                    mtime = 0.0
                candidates.append((mtime, [node, str(js)]))

    if candidates:
        candidates.sort(key=lambda item: item[0], reverse=True)
        return candidates[0][1]

    raise EmberProbeError(
        "未找到 EmberProbe MCP 服务器启动器（emberprobe-mcp）",
        _make_diagnostic(
            "MCP_LAUNCHER_NOT_FOUND",
            "EmberProbe MCP launcher (emberprobe-mcp) was not found.",
            "VS Code 中的 EmberProbe 扩展尚未激活，或本机尚未生成全局 MCP 启动器。",
            [
                "在 VS Code 中打开当前工程并确保 EmberProbe 扩展已激活（v0.9.6+）。",
                "在 EmberProbe 侧边栏「Agent 配置」中开启「工作区 Agent 访问」。",
                "也可通过环境变量 EMBERPROBE_MCP_PATH 手动指定 emberprobe-mcp 路径。",
            ],
            retryable=True,
        ),
    )


def _extract_tool_payload(rpc_result: dict[str, Any]) -> tuple[dict[str, Any], bool]:
    """从 MCP tools/call 结果中提取结构化 JSON 与 isError 标记。"""
    is_error = bool(rpc_result.get("isError", False))
    sc = rpc_result.get("structuredContent")
    if isinstance(sc, dict):
        return sc, is_error
    for item in rpc_result.get("content", []) or []:
        if isinstance(item, dict) and item.get("type") == "text":
            txt = str(item.get("text", "")).strip()
            if not txt:
                continue
            try:
                parsed = json.loads(txt)
                if isinstance(parsed, dict):
                    return parsed, is_error
            except Exception:
                return {"message": txt}, is_error
    return {}, is_error


def _raise_if_tool_error(tool_name: str, payload: dict[str, Any], is_error: bool) -> None:
    if not is_error and payload.get("ok") is not False:
        return
    err_obj = payload.get("error") if isinstance(payload.get("error"), dict) else {}
    msg = (
        err_obj.get("message")
        or payload.get("message")
        or f"EmberProbe MCP 工具 {tool_name} 调用失败"
    )
    diag = payload if isinstance(payload, dict) and err_obj else _make_diagnostic(
        str(err_obj.get("code") or "MCP_TOOL_ERROR"),
        str(msg),
        str(err_obj.get("likelyCause") or "EmberProbe MCP 返回错误。"),
        list(err_obj.get("suggestedActions") or ["检查 EmberProbe 侧边栏连接与探针状态后重试。"]),
        retryable=bool(err_obj.get("retryable", True)),
        details={"tool": tool_name, "raw": payload},
    )
    raise EmberProbeError(str(msg), diag)


class _McpSession:
    """持久化 stdio MCP JSON-RPC 2.0 客户端，支持并发串行化、超时中断与断线自动重建。"""

    def __init__(self, workspace: Path):
        self.workspace = workspace
        self._lock = threading.Lock()
        self._proc: subprocess.Popen[str] | None = None
        self._rx_queue: queue.Queue[dict[str, Any] | Exception | None] | None = None
        self._stderr_tail: list[str] = []
        self._req_id = 0
        self._cmd: list[str] | None = None

    def close(self) -> None:
        with self._lock:
            self._close_locked()

    def _close_locked(self) -> None:
        proc = self._proc
        self._proc = None
        self._rx_queue = None
        if proc is not None:
            try:
                if proc.stdin:
                    proc.stdin.close()
            except Exception:
                pass
            try:
                proc.terminate()
                proc.wait(timeout=1.5)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

    def _ensure_started_locked(self, timeout_s: float) -> None:
        if self._proc is not None and self._proc.poll() is None:
            return
        self._close_locked()
        cmd = find_mcp_command()
        self._cmd = cmd
        self._stderr_tail = []
        env = os.environ.copy()
        env.setdefault("EMBERPROBE_WORKSPACE", str(self.workspace))
        try:
            proc = subprocess.Popen(
                cmd,
                cwd=str(self.workspace),
                env=env,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                encoding="utf-8",
                errors="replace",
                bufsize=1,
            )
        except OSError as exc:
            raise EmberProbeError(
                f"无法启动 EmberProbe MCP 服务器: {exc}",
                _make_diagnostic(
                    "MCP_SPAWN_FAILED",
                    str(exc),
                    "无法执行 emberprobe-mcp 启动脚本或 Node/VS Code 运行时。",
                    [
                        "在 VS Code 的 EmberProbe 侧边栏点击「MCP 服务器 -> 检测连通性」确认本地服务器可启动。",
                        "检查 emberprobe-mcp 文件权限或配置 EMBERPROBE_MCP_PATH。",
                    ],
                    retryable=True,
                    details={"cmd": cmd},
                ),
            ) from exc

        rx_q: queue.Queue[dict[str, Any] | Exception | None] = queue.Queue()

        def _stdout_reader() -> None:
            assert proc.stdout is not None
            try:
                for line in proc.stdout:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        rx_q.put(json.loads(line))
                    except Exception:
                        continue
            except Exception as exc:
                rx_q.put(exc)
            finally:
                rx_q.put(None)

        def _stderr_reader() -> None:
            assert proc.stderr is not None
            try:
                for line in proc.stderr:
                    txt = line.rstrip()
                    if txt:
                        self._stderr_tail.append(txt)
                        if len(self._stderr_tail) > 20:
                            self._stderr_tail = self._stderr_tail[-20:]
            except Exception:
                pass

        threading.Thread(target=_stdout_reader, daemon=True, name="emberprobe-mcp-stdout").start()
        threading.Thread(target=_stderr_reader, daemon=True, name="emberprobe-mcp-stderr").start()

        self._proc = proc
        self._rx_queue = rx_q

        # 标准 MCP 握手
        self._rpc_locked(
            "initialize",
            {
                "protocolVersion": "2024-11-05",
                "capabilities": {},
                "clientInfo": {"name": "sentry-chassis-id-studio", "version": "2.0"},
            },
            timeout_s=min(15.0, timeout_s),
        )
        self._notify_locked("notifications/initialized", {})

    def _notify_locked(self, method: str, params: dict[str, Any]) -> None:
        if self._proc is None or self._proc.stdin is None:
            return
        msg = json.dumps({"jsonrpc": "2.0", "method": method, "params": params}, ensure_ascii=False)
        try:
            self._proc.stdin.write(msg + "\n")
            self._proc.stdin.flush()
        except OSError:
            self._close_locked()

    def _rpc_locked(self, method: str, params: dict[str, Any], timeout_s: float) -> dict[str, Any]:
        if self._proc is None or self._proc.stdin is None or self._rx_queue is None:
            raise EmberProbeError("EmberProbe MCP 会话未初始化")
        self._req_id += 1
        req_id = self._req_id
        payload = json.dumps(
            {"jsonrpc": "2.0", "id": req_id, "method": method, "params": params},
            ensure_ascii=False,
        )
        try:
            self._proc.stdin.write(payload + "\n")
            self._proc.stdin.flush()
        except OSError as exc:
            stderr_note = " | ".join(self._stderr_tail[-3:])
            self._close_locked()
            raise EmberProbeError(
                f"EmberProbe MCP 管道写入失败: {exc}",
                _make_diagnostic(
                    "MCP_PIPE_BROKEN",
                    str(exc),
                    "EmberProbe MCP 子进程已意外退出，下次请求将自动重连。",
                    ["确认 VS Code 正在运行且 EmberProbe 扩展处于激活状态。", "点击「立即重连」重建 MCP 会话。"],
                    retryable=True,
                    details={"stderrTail": stderr_note},
                ),
            ) from exc

        deadline = threading.Event()
        import time

        end_t = time.monotonic() + timeout_s
        while True:
            rem = end_t - time.monotonic()
            if rem <= 0:
                self._close_locked()
                raise EmberProbeError(
                    f"EmberProbe MCP 请求超时（{timeout_s:.0f}s，方法 {method}）",
                    _make_diagnostic(
                        "MCP_TIMEOUT",
                        f"MCP request {method} timed out after {timeout_s:.1f}s",
                        "EmberProbe MCP 或底层探针长时间未响应，已重置本地 MCP 会话。",
                        [
                            "检查无线/USB DAPLink 与目标板供电是否正常。",
                            "确认 EmberProbe 侧边栏没有卡死的采样或烧录任务后重试。",
                        ],
                        retryable=True,
                        details={"method": method, "timeout_s": timeout_s},
                    ),
                )
            try:
                item = self._rx_queue.get(timeout=min(rem, 0.5))
            except queue.Empty:
                if self._proc is not None and self._proc.poll() is not None:
                    rc = self._proc.poll()
                    stderr_note = " | ".join(self._stderr_tail[-4:])
                    self._close_locked()
                    raise EmberProbeError(
                        f"EmberProbe MCP 进程异常退出 (exit={rc}){(': ' + stderr_note) if stderr_note else ''}",
                        _make_diagnostic(
                            "MCP_PROCESS_EXITED",
                            f"emberprobe-mcp exited with code {rc}",
                            stderr_note or "EmberProbe MCP 子进程在响应前退出。",
                            ["检查 VS Code EmberProbe 扩展是否正常激活，再点击「立即重连」。"],
                            retryable=True,
                            details={"returncode": rc, "stderrTail": stderr_note},
                        ),
                    )
                continue

            if item is None:
                rc = self._proc.poll() if self._proc is not None else None
                stderr_note = " | ".join(self._stderr_tail[-4:])
                self._close_locked()
                raise EmberProbeError(
                    f"EmberProbe MCP 连接已关闭 (exit={rc}){(': ' + stderr_note) if stderr_note else ''}",
                    _make_diagnostic(
                        "MCP_EOF",
                        f"emberprobe-mcp closed stdout (exit={rc})",
                        stderr_note or "EmberProbe MCP 进程关闭了通信管道。",
                        ["确认 VS Code 窗口与 EmberProbe 扩展仍在运行，点击「立即重连」。"],
                        retryable=True,
                        details={"returncode": rc, "stderrTail": stderr_note},
                    ),
                )
            if isinstance(item, Exception):
                self._close_locked()
                raise EmberProbeError(
                    f"读取 EmberProbe MCP 响应异常: {item}",
                    _make_diagnostic(
                        "MCP_READ_ERROR",
                        str(item),
                        "读取 MCP stdout 通道时发生异常，已重置连接。",
                        ["稍后自动重连或点击「立即重连」。"],
                        retryable=True,
                    ),
                )
            if isinstance(item, dict) and item.get("id") == req_id:
                if "error" in item and isinstance(item["error"], dict):
                    err = item["error"]
                    raise EmberProbeError(
                        str(err.get("message") or f"MCP JSON-RPC 错误 ({err.get('code')})"),
                        _make_diagnostic(
                            f"MCP_RPC_{err.get('code', 'ERROR')}",
                            str(err.get("message") or "JSON-RPC error"),
                            "EmberProbe MCP 协议调用返回 JSON-RPC 错误。",
                            ["升级 VS Code EmberProbe 扩展到最新版本后重试。"],
                            retryable=False,
                            details=err,
                        ),
                    )
                res = item.get("result")
                return res if isinstance(res, dict) else {}
        _ = deadline  # unused sentinel

    def call_tool(self, tool_name: str, arguments: dict[str, Any], timeout_s: float = 25.0) -> dict[str, Any]:
        with self._lock:
            self._ensure_started_locked(timeout_s)
            try:
                rpc_res = self._rpc_locked(
                    "tools/call",
                    {"name": tool_name, "arguments": arguments},
                    timeout_s=timeout_s,
                )
            except EmberProbeError as exc:
                # 仅在本地 MCP 子进程刚断开/EOF 时自动重建并透明重试一次只读查询
                if exc.code in ("MCP_PIPE_BROKEN", "MCP_EOF") and tool_name in (
                    "variables_read",
                    "variables_list",
                    "sampling_status",
                    "watch_list",
                    "chart_panels_list",
                    "config_get",
                ):
                    self._ensure_started_locked(timeout_s)
                    rpc_res = self._rpc_locked(
                        "tools/call",
                        {"name": tool_name, "arguments": arguments},
                        timeout_s=timeout_s,
                    )
                else:
                    raise

        payload, is_error = _extract_tool_payload(rpc_res)
        _raise_if_tool_error(tool_name, payload, is_error)
        return payload


_SESSION = _McpSession(ROOT)
atexit.register(_SESSION.close)


def reconnect() -> None:
    """关闭并重置本地 EmberProbe MCP 会话，下次调用将重新建立连接。"""
    _SESSION.close()


def call_mcp_tool(tool_name: str, arguments: dict[str, Any], timeout_s: float = 25.0) -> dict[str, Any]:
    return _SESSION.call_tool(tool_name, arguments, timeout_s=timeout_s)


def _normalize_firmware_consistency(raw: Any) -> str:
    if isinstance(raw, dict):
        return str(raw.get("status") or "unknown")
    if isinstance(raw, str) and raw:
        return raw
    return "unknown"


def _extract_struct_fields(item: dict[str, Any]) -> dict[str, Any]:
    """把 EmberProbe 返回的 DWARF 结构体树拍平为 {field_name: value}（兼容 members 与 fields）。"""
    out: dict[str, Any] = {}
    tree = item.get("tree") if isinstance(item, dict) else None
    if not isinstance(tree, dict):
        return out
    members = tree.get("members") if isinstance(tree.get("members"), list) else tree.get("fields", [])
    for field in members or []:
        name = field.get("name")
        if not name:
            continue
        val = field.get("value")
        if val is None and field.get("valueText") is not None:
            try:
                val = float(field["valueText"])
            except Exception:
                val = field["valueText"]
        out[name] = val
    return out


def _extract_array_elements(item: dict[str, Any]) -> list[dict[str, Any]]:
    """把 EmberProbe 返回的 struct 数组切片树解成字典列表（兼容 members 与 fields）。"""
    tree = item.get("tree") if isinstance(item, dict) else None
    if not isinstance(tree, dict) or tree.get("kind") != "array":
        return []
    rows: list[dict[str, Any]] = []
    for elem in tree.get("elements", []) or []:
        row: dict[str, Any] = {"_index": elem.get("index")}
        members = elem.get("members") if isinstance(elem.get("members"), list) else elem.get("fields", [])
        for field in members or []:
            name = field.get("name")
            if not name:
                continue
            val = field.get("value")
            if val is None and field.get("valueText") is not None:
                try:
                    val = float(field["valueText"])
                except Exception:
                    val = field["valueText"]
            row[name] = val
        rows.append(row)
    return rows


def read_variables(variables: list[str], timeout_s: float = 25.0) -> dict[str, Any]:
    """通过 EmberProbe MCP `variables_read` 读取一组变量/结构体/数组切片。"""
    return call_mcp_tool("variables_read", {"variables": list(variables)}, timeout_s=timeout_s)


def read_live_status() -> dict[str, Any]:
    """一次无侵入读取 chassis_power_id_live 与 chassis_power_id_ctrl。"""
    res = read_variables(["chassis_power_id_live", "chassis_power_id_ctrl"])
    values = res.get("values", {}) if isinstance(res, dict) else {}
    live = _extract_struct_fields(values.get("chassis_power_id_live", {}))
    ctrl = _extract_struct_fields(values.get("chassis_power_id_ctrl", {}))
    if not live and not ctrl:
        verrs = res.get("variableErrors", []) if isinstance(res, dict) else []
        if verrs:
            first = verrs[0] if isinstance(verrs[0], dict) else {}
            err_msg = first.get("message") or f"无法读取功率标定变量: {first.get('requestedName', '')}"
            raise EmberProbeError(str(err_msg), {"ok": False, "error": first})
    return {
        "firmwareConsistency": _normalize_firmware_consistency(res.get("firmwareConsistency")),
        "firmwareConsistencyDetail": res.get("firmwareConsistency") if isinstance(res.get("firmwareConsistency"), dict) else None,
        "warnings": res.get("warnings", []),
        "partial": bool(res.get("partial", False)),
        "variableErrors": res.get("variableErrors", []),
        "live": live,
        "ctrl": ctrl,
    }


def write_variables(
    assignments: dict[str, Any],
    confirmation_id: str | None = None,
    remember: bool = False,
) -> dict[str, Any]:
    """经 EmberProbe MCP `variables_write` 写变量；若需确认则原样返回 confirmationRequired 计划。"""
    args: dict[str, Any] = {
        "values": [{"name": str(k), "value": v} for k, v in assignments.items()],
    }
    if confirmation_id:
        args["confirmationId"] = str(confirmation_id)
        if remember:
            args["remember"] = True
    return call_mcp_tool("variables_write", args, timeout_s=30.0)


def add_watches_and_start_sampling(
    variables: list[str],
    start_sampling: bool = True,
    interval_ms: int = 100,
    destination: str = "both",
) -> dict[str, Any]:
    """把指定变量加入 EmberProbe 侧边栏/曲线图，并可选启动实时采样。"""
    add_res = call_mcp_tool(
        "watch_add",
        {"variables": list(variables), "destination": destination},
        timeout_s=20.0,
    )
    samp_res = None
    if start_sampling:
        samp_res = call_mcp_tool(
            "sampling_control",
            {"action": "start", "intervalMs": int(interval_ms)},
            timeout_s=20.0,
        )
    return {"added": add_res, "sampling": samp_res}


def add_live_watches_to_emberprobe(start_sampling: bool = True, interval_ms: int = 100) -> dict[str, Any]:
    """把实时功率对比变量一键加入 EmberProbe 侧边栏与曲线图。"""
    return add_watches_and_start_sampling(
        LIVE_WATCH_VARS,
        start_sampling=start_sampling,
        interval_ms=interval_ms,
        destination="both",
    )


def pull_struct_array_slices(
    array_expr_prefix: str,
    total: int,
    initial_chunk: int = 128,
    min_chunk: int = 8,
    progress_cb: Callable[[int, int, str], None] | None = None,
) -> list[dict[str, Any]]:
    """通过 MCP 半开切片 `[idx:end)` 无线拉取任意结构体数组并校验索引连续性。"""
    rows: list[dict[str, Any]] = []
    chunk = max(min_chunk, initial_chunk)
    idx = 0
    while idx < total:
        end = min(total, idx + chunk)
        expr = f"{array_expr_prefix}[{idx}:{end}]"
        if progress_cb:
            progress_cb(idx, total, f"无线拉取切片 {expr} ({idx}/{total})...")
        try:
            res = read_variables([expr], timeout_s=30.0)
        except EmberProbeError as exc:
            if "BUDGET" in exc.code.upper() and chunk > min_chunk:
                chunk = max(min_chunk, chunk // 2)
                continue
            raise

        item = res.get("values", {}).get(expr, {}) if isinstance(res, dict) else {}
        if res.get("partial") and not item.get("tree") and chunk > min_chunk:
            chunk = max(min_chunk, chunk // 2)
            continue

        elems = _extract_array_elements(item)
        expected = end - idx
        if len(elems) != expected:
            # 容错：若远端返回连续前缀且非空，仅在切片过大时先降档重试
            if not elems and chunk > min_chunk:
                chunk = max(min_chunk, chunk // 2)
                continue
            if len(elems) < expected and chunk > min_chunk:
                chunk = max(min_chunk, chunk // 2)
                continue
            raise EmberProbeError(
                f"切片 {expr} 返回元素数 {len(elems)} 与预期 {expected} 不一致",
                _make_diagnostic(
                    "SLICE_COUNT_MISMATCH",
                    f"Slice {expr} returned {len(elems)} elements, expected {expected}",
                    "无线切片读取返回的样本数与请求区间不一致。",
                    ["确认录制已进入 DONE 状态且固件 ELF 一致后重新拉取。"],
                    retryable=True,
                    details={"expr": expr, "got": len(elems), "expected": expected},
                ),
            )

        for offset, row in enumerate(elems):
            got_idx = row.get("_index")
            if got_idx is not None and int(got_idx) != idx + offset:
                raise EmberProbeError(
                    f"切片 {expr} 索引不连续（期望 {idx + offset}，实际 {got_idx}）",
                    _make_diagnostic(
                        "SLICE_INDEX_MISMATCH",
                        f"Expected index {idx + offset}, got {got_idx}",
                        "切片返回的元素索引与请求位置不匹配。",
                        ["重新点击「拉取」重试。"],
                        retryable=True,
                    ),
                )
        rows.extend(elems)
        idx = end
    return rows


def pull_ccmr_log(
    out_path: Path,
    progress_cb: Callable[[int, int, str], None] | None = None,
    header_validator: Callable[[pid_tool.PowerIdHeader], None] | None = None,
) -> tuple[Path, pid_tool.PowerIdRun]:
    """通过 EmberProbe MCP 无线切片拉取 chassis_power_id_log 并保存为标准 .bin 文件。"""
    if progress_cb:
        progress_cb(0, 1, "正在读取 CCMRAM 录制头 (chassis_power_id_log.header)...")
    hdr_res = read_variables(["chassis_power_id_log.header"])
    hdr_map = _extract_struct_fields(hdr_res.get("values", {}).get("chassis_power_id_log.header", {}))
    if not hdr_map or int(hdr_map.get("magic", 0)) != pid_tool.PWID_MAGIC:
        raise EmberProbeError(
            "未读到有效的 chassis_power_id_log.header（请确认已用 CHASSIS_POWER_ID_ENABLE=1 编译烧录）",
            _make_diagnostic(
                "PWID_HEADER_INVALID",
                "Invalid or missing chassis_power_id_log.header",
                "目标 CCMRAM 中未检测到 PWID 魔数，可能未开启 CHASSIS_POWER_ID_ENABLE=1 或未烧录最新固件。",
                [
                    "确认 user/calib/calib_config.h 中 CHASSIS_POWER_ID_ENABLE=1U 并已烧录。",
                    "确认 EmberProbe 选择的 ELF 与车端运行固件一致。",
                ],
                retryable=False,
                details={"header": hdr_map},
            ),
        )

    header = pid_tool.PowerIdHeader(
        magic=int(hdr_map["magic"]),
        version=int(hdr_map["version"]),
        header_size=int(hdr_map["header_size"]),
        sample_size=int(hdr_map["sample_size"]),
        capacity=int(hdr_map["capacity"]),
        count=int(hdr_map["count"]),
        dropped_cycles=int(hdr_map["dropped_cycles"]),
        total_cycles=int(hdr_map["total_cycles"]),
        decimation=int(hdr_map["decimation"]),
        state=int(hdr_map["state"]),
        start_tick_ms=int(hdr_map["start_tick_ms"]),
        stop_tick_ms=int(hdr_map["stop_tick_ms"]),
        period_s=float(hdr_map["period_s"]),
        raw_per_nm=float(hdr_map["raw_per_nm"]),
        reduction_ratio=float(hdr_map["reduction_ratio"]),
        run_id=int(hdr_map["run_id"]),
    )

    total = header.count
    if total == 0:
        raise EmberProbeError(
            "车端录制计数 count == 0，请先触发录制并等待录完后再拉取。",
            _make_diagnostic(
                "PWID_EMPTY_BUFFER",
                "Recorded sample count is 0",
                "CCMRAM 中尚无录制帧。",
                ["先点击「① 自动P0」「② 自动空转」或「③~⑤ ARM」完成一次录制后再拉取。"],
                retryable=False,
            ),
        )

    if header_validator is not None:
        header_validator(header)

    elems = pull_struct_array_slices(
        "chassis_power_id_log.samples",
        total=total,
        initial_chunk=128,
        min_chunk=8,
        progress_cb=progress_cb,
    )

    samples: list[tuple[Any, ...]] = []
    for row in elems:
        samples.append(
            (
                int(row["tick_start_ms"]) & 0xFFFFFFFF,
                float(row["p_cap_w"]),
                float(row["sum_tau_fdb_sq"]),
                float(row["sum_tau_fdb_w"]),
                float(row["sum_tau_cmd_sq"]),
                float(row["sum_tau_cmd_w"]),
                float(row["sum_w_sq"]),
                int(row["p_ref_q5"]),
                int(row["cap_rx_seq"]) & 0xFFFF,
                int(row["cap_age_ms"]) & 0xFF,
                int(row["motor_age_max_ms"]) & 0xFF,
                int(row["flags"]) & 0xFF,
                int(row["cap_energy"]) & 0xFF,
                int(row["window_span_ms"]) & 0xFF,
                int(row["valid_count"]) & 0xFF,
                int(row["peak_temp_c"]) & 0xFF,
                int(row["mode_behavior"]) & 0xFF,
            )
        )

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(pid_tool.pack_dump_bytes(header, samples))
    if progress_cb:
        progress_cb(total, total, f"拉取完成：{out_path.name} ({total} 帧)")
    return out_path, pid_tool.load_dump(out_path)
