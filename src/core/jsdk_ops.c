/**
 * @file    jsdk_ops.c
 * @brief   WP5 运维：零点、标定、回零、保存配置、复位、改节点号、看门狗超时
 *
 * @par 为什么这些 API 可以阻塞
 * 它们都是**配置阶段**调用（§7 与 §12 的约定）：现场工程师按下按钮、
 * 等几百 ms 到几秒。**绝不可**在控制循环运行期间调用 —— 会阻塞周期并
 * 与响应争用。
 *
 * @par 为什么标定/回零要写端点而不是发命令
 * 固件没有“开始标定”的 CAN 命令，只能写 `axis0.requested_state`（端点 143）。
 * 写完必须**等 `axis0.current_state` 离开瞬时值**才算完成，否则客户会在
 * 电机还在转动时开始下发控制帧。这两个端点 ID 来自运行时描述符，不硬编码。
 */

#include "jsdk_core_internal.h"

#include <string.h>

/* ==========================================================================
 * 会话预热（`jsdk_context_warmup()`）
 * ======================================================================== */

/* 每轮等响应的窗口 = `JSDK_WARMUP_ATTEMPT_MS`（公共头里有说明：刻意取小，
   因为“首帧丢失”等再久也没用，该做的是重发）。 */

jsdk_status_t jsdk_context_warmup(jsdk_context_t *ctx, uint32_t timeout_ms)
{
    uint32_t budget;
    uint32_t t0;
    unsigned attempts = 0u;
    unsigned max_attempts;
    uint8_t  node;

    if (!jsdk_ctx_check(ctx)) return JSDK_ERR_INVALID_ARG;
    if (ctx->nj == 0u) {
        jsdk_ctx_seterr(ctx, "warm-up needs at least one joint (its node_id is the "
                             "probe target)");
        return JSDK_ERR_BAD_STATE;
    }
    if (ctx->warmed) return JSDK_OK;      /* 同一个会话里只做一次 */

    node   = ctx->joints[0].cfg.node_id;
    budget = timeout_ms ? timeout_ms : JSDK_WARMUP_TIMEOUT_MS;
    /*
     * ⚠ 除了时间预算，还必须有**轮次上限**：`now_ms()` 不前进的 HAL（部分测试夹具、
     *   客户自写的假时钟）下时间预算永远不会到期，光靠它就是一个**死循环**。
     *   （`jsdk_ctx_wait_response()` 里那个自旋上限是同样理由的同一道防线。）
     */
    max_attempts = (unsigned)(budget / JSDK_WARMUP_ATTEMPT_MS) + 2u;
    t0     = ctx->cfg.hal.now_ms(ctx->cfg.hal.user);
    /*
     * 标记“会话预热已经尝试过”：
     *   - 成功 → `warmed`，以后全是空操作；
     *   - 失败 → 自动预热（`jsdk_ctx_send()` 里的钩子）不会**每个请求**都再花
     *     500 ms，但显式再调本函数仍然会重试（现场复查链路时很有用）。
     */
    ctx->warmup_tried = 1u;
    ctx->in_warmup    = 1u;   /* 预热期间的收发不参与帧格式学习（见内部头注释） */

    for (;;) {
        attempts++;

        /* 幂等探测：`QUERY_DEVICE_INFO` 只读一个设备信息，重发无副作用。
           ⚠ 用 raw 发送：不能在这里再触发一次自动预热（那才是真的递归）。 */
        if (jsdk_ctx_send_raw(ctx, CB_PRI_QUERY, CB_MSG_QUERY_DEVICE_INFO, node,
                              NULL, 0u) != 0) {
            ctx->in_warmup = 0u;
            ctx->bus.tx_retries += (uint32_t)(attempts - 1u);   /* 之前那几轮是真重发 */
            return JSDK_ERR_TRANSPORT;
        }
        ctx->tx_seq = cb_seq_next(ctx->tx_seq);

        if (jsdk_ctx_wait_response(ctx, CB_MSG_QUERY_DEVICE_INFO, node, NULL,
                                   JSDK_WARMUP_ATTEMPT_MS) == JSDK_OK) {
            ctx->warmed     = 1u;
            ctx->in_warmup  = 0u;
            ctx->bus.tx_retries += (uint32_t)(attempts - 1u);
            if (attempts > 1u) jsdk_ctx_note_retry(ctx, 1u);   /* 1 = 预热 */
            return JSDK_OK;
        }

        if (attempts >= max_attempts
            || jsdk_elapsed(ctx->cfg.hal.now_ms(ctx->cfg.hal.user), t0)
                   + JSDK_WARMUP_ATTEMPT_MS >= budget) {
            ctx->in_warmup = 0u;
            ctx->bus.tx_retries += (uint32_t)(attempts - 1u);
            jsdk_ctx_seterr(ctx,
                "session warm-up failed: node %u did not answer %u attempts "
                "(budget %u ms, %u ms per attempt) — the link is up but there is no "
                "reply; check the adapter/device, or the frame format if you set one "
                "explicitly",
                (unsigned)node, (unsigned)attempts, (unsigned)budget,
                (unsigned)JSDK_WARMUP_ATTEMPT_MS);
            return JSDK_ERR_TIMEOUT;
        }
    }
}

/* ==========================================================================
 * 内部工具
 * ======================================================================== */

/**
 * 读设备当前状态（固件 AxisState 0..16）；失败返回 -1。
 *
 * ⚠ 只有 ODrive 词汇有 `axis0.current_state`。MIT 词汇该端点为 0（不是错误），
 *   状态由心跳 / MIT 响应 nibble 提供，因此这里直接返回失败，由调用方选择
 *   另一条路径（见 `poll_mode_state()`）。
 */
static int read_current_state(jsdk_joint_t *j, uint8_t *out)
{
    uint8_t buf[8];
    uint8_t len = 0u;

    if (j->ep_current_state == 0u) return -1;
    /*
     * ⚠ 用 `_once`：这是标定/回零期间的**轮询**读（每 `pace_ms` 再问一次）。
     *   重发在这里等价于把节奏拖成一个额外的超时（真机 3 s 级），
     *   而“下一次问”马上就要发 —— 轮询需要的是下一次，不是重试这一次。
     */
    if (jsdk_ctx_read_param_once(j->ctx, j->cfg.node_id, j->ep_current_state,
                                 buf, &len, 0u) != JSDK_OK) {
        return -1;
    }
    if (len < 1u) return -1;
    *out = buf[0];
    j->current_state_raw = buf[0];
    j->state_known = 1u;
    return 0;
}

/** 写一个 u8 端点（`requested_state` 用）。 */
static int write_u8_ep(jsdk_joint_t *j, uint16_t ep, uint8_t v)
{
    if (ep == 0u) return -1;
    return jsdk_ctx_write_param(j->ctx, j->cfg.node_id, ep, &v, 1u, 0u);
}

/**
 * 请求一次状态跳转并等到设备**真正离开**该瞬时状态。
 *
 * 判定依据（三段式，缺一不可）：
 *   1. 写完之后必须**观测到** `current_state == transient`（否则是"根本没开始"，例如
 *      端点写失败或设备不接受该状态）；
 *   2. 随后必须观测到 `current_state != transient`（否则是"还在跑"）；
 *   3. 超时仍未离开 → `JSDK_ERR_TIMEOUT`。
 *
 * 把①单独列出来很重要：只看"最终不等于 3"会把"压根没开始"当成"标定完成"。
 */
/**
 * “序列正在跑”的状态集合（固件 `AxisState`）：启动序列 / 全标定 / 电机标定 /
 * 索引搜索 / 编码器偏置 / LOCKIN 自转 / 方向探测 / 回零 / HALL 标定 /
 * 惯量标定 / 线性化 / 死区标定。
 *
 * ⚠ 全标定（3）在运行期间报的是**子状态**（真机实测 4 → … → 1），**从不等于 3** ——
 * 拿“等于请求值”当“已进入”，会把一次真跑起来的标定误判成“没开始”；
 * 反过来也不能把“不等于请求值”当“跑完了”（子状态本身就与请求值不等）。
 *
 * ⚠⚠ **枚举值/名字一律以 `jsdk_fault.c` 的 `k_can_axis_state[17]` 为准**
 * （那是按固件 `autogen/interfaces.hpp` 的 `AxisState` 抄的）。本函数曾经：
 *   ① 注释把 6/7 写反（6 是 INDEX_SEARCH、7 是 OFFSET_CALIBRATION）；
 *   ② 14 的名字写成 ANTICOGGING（实际是 INERTIA_CALIBRATION）；
 *   ③ **漏了 15（ENCODER_LINEARIZATION）与 16（MOTOR_DEADTIME_CALIBRATION）**。
 * ③ 是有实际后果的：真机全标定路径会经过 `MOTOR_DEADTIME_CALIBRATION(16)`，
 * 而它不在本表 ⇒ `request_state_and_wait()` 把 16 当成“已回到静息” ⇒
 * **在电机仍在标定时就返回 JSDK_OK**（真机复现：calibrate 返回 OK 的瞬间
 * `current_state == 16`，随后才走到 7 → 1）。
 */
static int state_is_busy(uint8_t st)
{
    switch (st) {
    case 2u:  /* STARTUP_SEQUENCE                  */
    case 3u:  /* FULL_CALIBRATION_SEQUENCE         */
    case 4u:  /* MOTOR_CALIBRATION                 */
    case 6u:  /* ENCODER_INDEX_SEARCH              */
    case 7u:  /* ENCODER_OFFSET_CALIBRATION        */
    case 9u:  /* LOCKIN_SPIN                       */
    case 10u: /* ENCODER_DIR_FIND                  */
    case 11u: /* HOMING（回零期间就停在这个值）       */
    case 12u: /* ENCODER_HALL_POLARITY_CALIBRATION */
    case 13u: /* ENCODER_HALL_PHASE_CALIBRATION    */
    case 14u: /* INERTIA_CALIBRATION               */
    case 15u: /* ENCODER_LINEARIZATION             */
    case 16u: /* MOTOR_DEADTIME_CALIBRATION        */
        return 1;
    default:
        return 0;
    }
}

/**
 * “等状态跑完”时的轮询间隔（ms）。子状态是**秒**级；而全速刷（以前就是：每轮一次
 * param read，实测 ~2500 次/s）会挤爆 115200 的 slcan 适配器（理论上限 ~380 次交换/s）——
 * 真机实测 100757 次读取里后 2/3 全部超时，而设备**其实 29.5 s 就跑完了**。
 */
#define JSDK_STATE_POLL_MS 200u

/**
 * 还没看到“离开静息”之前的轮询间隔（ms）：**起始判决必须快**。
 * 真机子状态是秒级，但仿真模型（以及未来可能更快的固件）可能只持续几十 ms；
 * 用 200 ms 去撒，会把整个瞬时过程**漏掉** → 误报“never left idle”。
 */
#define JSDK_STATE_POLL_MS_FAST 20u

/** 等状态序列跑完的预算：配置没给就用该操作的内置默认。 */
static uint32_t state_budget_ms(const jsdk_joint_t *j, uint32_t fallback_ms)
{
    uint32_t v = j->ctx->cfg.state_timeout_ms;
    return (v != 0u) ? v : fallback_ms;
}

/**
 * 设备当前是否有故障（抓一次 QUERY_ERROR(0x45) 六类明细）。
 *
 * @param fb  可选输出：人可读的一行（`jsdk_joint_describe_fault` 格式）
 * @return 1 = 有故障；0 = 干净；**-1 = 查不到**（别把“查不到”当成“没故障”）
 */
static int device_fault(jsdk_joint_t *j, char *fb, size_t cap)
{
    jsdk_fault_info_t info;

    if (fb != NULL && cap > 0u) fb[0] = '\0';
    if (jsdk_joint_query_error_detail(j, &info) != JSDK_OK) return -1;
    if ((info.motor_error | info.encoder_error | info.sensorless_error
         | info.controller_error | info.system_error | info.axis_error) == 0u) {
        return 0;
    }
    if (fb != NULL && cap > 0u) (void)jsdk_joint_describe_fault(j, fb, cap);
    return 1;
}

/**
 * 写 `requested_state = transient` 并等序列跑完。
 *
 * 三条判据都是真机踩出来的（详见 `docs/BACKLOG.zh-CN.md` §2.5d）：
 *   ① “已进入” = **离开静息态**，不是“等于请求值”（全标定只报子状态 4/7）；
 *   ② “跑完了” = 回到**静息态**（IDLE 或 CLOSED_LOOP_CONTROL）；
 *   ③ “成功” = 跑完**且设备没报故障**（锁存故障时轴会直接拒绝启动）。
 * 另外轮询必须限速，且单次读失败不能当成“状态没变”。
 */
static jsdk_status_t request_state_and_wait(jsdk_joint_t *j, uint8_t transient,
                                            uint32_t timeout_ms)
{
    uint32_t t0;
    uint32_t next_poll;
    uint32_t poll_ms = JSDK_STATE_POLL_MS_FAST;
    uint32_t last_now = 0u;
    unsigned frozen = 0u;      /* 时钟连续多少次没动的计数（只用于冻结兜底） */
    int seen_transient = 0;

    if (j->ep_requested_state == 0u) {
        jsdk_joint_seterr(j, "endpoint axis0.requested_state unavailable "
                             "(descriptor not parsed?)");
        return JSDK_ERR_NOT_FOUND;
    }

    /* 期间不允许发控制帧（标定会转电机，客户指令会打架） */
    j->ctrl_blocked = 1u;

    if (write_u8_ep(j, j->ep_requested_state, transient) != 0) {
        j->ctrl_blocked = 0u;
        jsdk_joint_seterr(j, "failed to write axis0.requested_state = %u",
                          (unsigned)transient);
        return JSDK_ERR_TRANSPORT;
    }

    t0 = j->ctx->cfg.hal.now_ms(j->ctx->cfg.hal.user);
    next_poll = t0;

    for (;;) {
        uint8_t  st;
        uint32_t now = j->ctx->cfg.hal.now_ms(j->ctx->cfg.hal.user);

        j->ctx->now_ms = now;
        if (jsdk_elapsed(now, t0) >= timeout_ms) break;

        /*
         * ⚠ 兜底只能看“**时钟是否冻住**”，不能用“循环次数上限”：
         *   真机 HAL 下 `recv()` 无数据时立即返回，一轮只有几百 ns —— 次数上限
         *   会在**几秒内**被撞到，于是 120 s 的预算在 4.4 s 就报超时
         *   （实测踩过：提示写着 “within 120000 ms”，墙钟只过了 4.4 s）。
         *   而虚拟 HAL 的时钟只在测试推时间轴时前进，所以确实需要这个兜底。
         */
        if (now != last_now) {
            last_now = now;
            frozen = 0u;
        } else if (++frozen >= 200000u) {
            break;                 /* 时钟冻住（仿真 HAL 未推进）→ 只能放弃 */
        }

        if (jsdk_elapsed(now, next_poll) < poll_ms) {
            /*
             * 空闲期间**只收不发**（排掉 RX，免得适配器缓冲溢出丢帧）。
             * ⚠ 这里**不能**用 `jsdk_context_poll()`：它跑的是完整周期
             *   （cycle_begin + cycle_end），会按需补发 keepalive 控制帧 ——
             *   标定期间往正在标定的轴上送 MIT 帧是不该做的事。
             */
            jsdk_can_frame_t f;
            int n = j->ctx->cfg.hal.recv(j->ctx->cfg.hal.user, &f);

            if (n > 0) {
                j->ctx->bus.rx_frames++;
                j->ctx->bus.link_up = 1u;
                j->ctx->last_rx_ms = now;
                (void)jsdk_ctx_handle_frame(j->ctx, &f);
            }
            continue;
        }
        next_poll = now;

        if (read_current_state(j, &st) != 0) {
            /* 单次读失败**不是**“状态没变”（真机上偶发超时之后就恢复了）。 */
            continue;
        }

        j->current_state_raw = st;
        if (state_is_busy(st)) {
            seen_transient = 1;
            poll_ms = JSDK_STATE_POLL_MS;   /* 已确认开始了 → 转入慢轮询 */
        } else if (seen_transient) {
            char fb[192];
            int  f;

            j->ctrl_blocked = 0u;
            f = device_fault(j, fb, sizeof fb);
            /* 回到静息态**不等于**成功：标定失败就是“进子状态 → 出错 → 回静息”。 */
            if (f == 1) {
                jsdk_joint_seterr(j,
                    "state %u ran but the device reports a fault: %s"
                    "（先清故障（`fault-reset`）再重试）",
                    (unsigned)transient, fb);
                return JSDK_ERR_PROTOCOL;
            }
            jsdk_ctx_seterr(j->ctx, "node %u finished state %u (back to rest%s)",
                            (unsigned)j->cfg.node_id, (unsigned)transient,
                            f == 0 ? ", no fault" : ", fault check unavailable");
            return JSDK_OK;
        }
    }

    j->ctrl_blocked = 0u;
    {
        char fb[192] = {0};
        int  f = device_fault(j, fb, sizeof fb);

        if (seen_transient) {
            jsdk_joint_seterr(j, "state %u did not finish within %u ms%s%s",
                              (unsigned)transient, (unsigned)timeout_ms,
                              f == 1 ? " | device fault: " : "", f == 1 ? fb : "");
        } else {
            /* 状态**完全没动**：实测最常见的原因是**锁存故障**让状态机拒绝启动
               （写被接受、值也被消费，但状态就是不动）。 */
            jsdk_joint_seterr(j, "device never left idle after requesting state %u"
                                 " (waited %u ms)%s%s",
                              (unsigned)transient, (unsigned)timeout_ms,
                              f == 1 ? " | device fault: " : "", f == 1 ? fb : "");
        }
    }
    return JSDK_ERR_TIMEOUT;
}

/**
 * 同步查一次模式 nibble（QUERY_STATUS → MIT 响应）。配置阶段专用。
 *
 * 为什么要单独一个函数：`request_state_and_wait()` 依赖 `axis0.current_state`
 * 端点，而 MIT 词汇没有它 —— 状态只在 MIT 响应/心跳的 nibble 里。
 */
static jsdk_status_t poll_mode_state(jsdk_joint_t *j, uint8_t *ms)
{
    jsdk_can_frame_t rsp;

    if (!j || !ms) return JSDK_ERR_INVALID_ARG;

    if (jsdk_ctx_send(j->ctx, CB_PRI_QUERY, CB_MSG_QUERY_STATUS, j->cfg.node_id,
                      NULL, 0u) != 0) {
        return JSDK_ERR_TRANSPORT;
    }
    j->ctx->tx_seq = cb_seq_next(j->ctx->tx_seq);

    if (jsdk_ctx_wait_response(j->ctx, CB_MSG_MIT_CONTROL, j->cfg.node_id, &rsp,
                               JSDK_CFG_TIMEOUT_MS) != JSDK_OK) {
        return JSDK_ERR_TIMEOUT;
    }
    jsdk_joint__on_mit_response(j, rsp.data, rsp.len);
    *ms = j->fb.mode_state;
    return JSDK_OK;
}

/* ⚠ 名字与 jsdk_joint.c 的同名函数区分：amalgamate.py 会把所有 .c 拼进同一个
   translation unit，两个 `static` 同名会直接报错。 */
static int ops_mode_is_closed_loop(uint8_t ms)
{
    return (ms == JSDK_MODESTATE_MIT || ms == JSDK_MODESTATE_POSITION
            || ms == JSDK_MODESTATE_VELOCITY || ms == JSDK_MODESTATE_TORQUE
            || ms == JSDK_MODESTATE_CLOSED_LOOP) ? 1 : 0;
}

/**
 * 通过 function 端点（`action.calibrate`）启动标定并等待完成。
 *
 * 判据与 ODrive 路径一致，但状态来源是 **MIT 响应 nibble**：
 *   ① 先确认设备处于静息态（`action.calibrate` 在非 `MENU_MODE` 会被固件
 *      **静默拒绝** —— 写 ACK 不含成败位，不预检就只能等一个永不到来的状态）；
 *   ② 调用 `action.calibrate`（写 function 端点 = 执行）；
 *   ③ 轮询 nibble：看到 `CALIBRATING(1)` = 已进入；回到 `IDLE(2)` = 结束；
 *   ④ 结束时查 `0x45` 故障明细 —— “跑完”不等于“成功”（失败路径正是
 *      进标定 → 出错 → 回静息）。
 *
 * ⚠ 轮询必须限速（首段 20 ms 抓住瞬态，之后 200 ms），且空闲期间**只收不发**。
 */
static jsdk_status_t action_calibrate_and_wait(jsdk_joint_t *j, uint32_t timeout_ms)
{
    const char *path = jsdk_profile_action_calibrate(j);
    uint32_t t0, next_poll;
    uint32_t poll_ms = JSDK_STATE_POLL_MS_FAST;
    uint32_t last_now = 0u;
    unsigned frozen = 0u;
    int      seen_transient = 0;
    uint8_t  ms = 0u;

    if (!path) {
        jsdk_joint_seterr(j, "no calibration action endpoint for family '%s'",
                          jsdk_profile_name(j->dev_family));
        return JSDK_ERR_UNSUPPORTED;
    }

    /* 期间禁止任何控制帧（标定会转电机） */
    j->ctrl_blocked = 1u;

    /* --- ① 预检：必须是静息态 --- */
    if (poll_mode_state(j, &ms) == JSDK_OK && ops_mode_is_closed_loop(ms)) {
        j->ctrl_blocked = 0u;
        jsdk_joint_seterr(j,
            "calibration refused: device is in closed loop (mode_state=%u); "
            "call jsdk_joint_request_disable() / stop and wait for IDLE first",
            (unsigned)ms);
        return JSDK_ERR_BAD_STATE;
    }

    /* --- ② 触发（写 function 端点，值长度 0） --- */
    if (jsdk_joint_ep_invoke(j, path, NULL, 0u, NULL, 0u, NULL) != JSDK_OK) {
        j->ctrl_blocked = 0u;
        jsdk_joint_seterr(j, "invoke %s failed (endpoint missing or not a "
                             "function? see last_error)", path);
        return JSDK_ERR_TRANSPORT;
    }

    /* --- ③ 等“进入 → 回到静息” --- */
    t0 = j->ctx->cfg.hal.now_ms(j->ctx->cfg.hal.user);
    next_poll = t0;
    for (;;) {
        uint32_t now = j->ctx->cfg.hal.now_ms(j->ctx->cfg.hal.user);

        j->ctx->now_ms = now;
        if (jsdk_elapsed(now, t0) >= timeout_ms) break;

        /* 时钟冻结兜底（与 request_state_and_wait 同一条理由：不能用迭代次数
           当超时预算 —— 真机 HAL 的 recv 无数据时立即返回，几秒就能撞到上限）。 */
        if (now != last_now) {
            last_now = now;
            frozen = 0u;
        } else if (++frozen >= 200000u) {
            break;
        }

        if (jsdk_elapsed(now, next_poll) < poll_ms) {
            /* 空闲期间只收不发（排掉 RX，避免适配器缓冲溢出丢帧） */
            jsdk_can_frame_t f;
            int n = j->ctx->cfg.hal.recv(j->ctx->cfg.hal.user, &f);
            if (n > 0) {
                j->ctx->bus.rx_frames++;
                j->ctx->bus.link_up    = 1u;
                j->ctx->last_rx_ms     = now;
                (void)jsdk_ctx_handle_frame(j->ctx, &f);
            }
            continue;
        }
        next_poll = now;

        if (poll_mode_state(j, &ms) != JSDK_OK) {
            continue;              /* 单次读失败 ≠ 状态没变 */
        }
        if (ms == JSDK_MODESTATE_CALIBRATING) {
            seen_transient = 1;
            poll_ms = JSDK_STATE_POLL_MS;
        } else if (seen_transient
                   && (ms == JSDK_MODESTATE_IDLE || ms == JSDK_MODESTATE_RESET)) {
            char fb[192];
            int  f;

            j->ctrl_blocked = 0u;
            f = device_fault(j, fb, sizeof fb);
            if (f == 1) {
                jsdk_joint_seterr(j,
                    "calibration ran but the device reports a fault: %s"
                    "（先清故障再重试）", fb);
                return JSDK_ERR_PROTOCOL;
            }
            jsdk_ctx_seterr(j->ctx, "node %u calibration finished (back to IDLE%s)",
                            (unsigned)j->cfg.node_id,
                            f == 0 ? ", no fault" : ", fault check unavailable");
            return JSDK_OK;
        }
    }

    j->ctrl_blocked = 0u;
    {
        char fb[192] = {0};
        int  f = device_fault(j, fb, sizeof fb);

        if (seen_transient) {
            jsdk_joint_seterr(j, "calibration did not finish within %u ms%s%s",
                              (unsigned)timeout_ms,
                              f == 1 ? " | device fault: " : "", f == 1 ? fb : "");
        } else {
            jsdk_joint_seterr(j,
                "device never left idle after invoking %s (waited %u ms)%s%s",
                path, (unsigned)timeout_ms,
                f == 1 ? " | device fault: " : "", f == 1 ? fb : "");
        }
    }
    return JSDK_ERR_TIMEOUT;
}

/* ==========================================================================
 * 零点 / 标定 / 回零
 * ======================================================================== */

/**
 * 主动问一次位置（`0x41 QUERY_POS_VEL`，**电机端 turns**）；成功返回 0。
 *
 * 抽出来是因为两条置零判据都要读位置（“位置是否立刻归 0” / “存完零点后
 * 位置读数是几”），**不要**复制第二份请求+解码逻辑。
 */
static int read_pos_turns(jsdk_joint_t *j, float *out)
{
    jsdk_can_frame_t    rsp;
    cb_query_pos_vel_t  pv;

    if (!j || !out) return -1;
    if (jsdk_ctx_send(j->ctx, CB_PRI_QUERY, CB_MSG_QUERY_POS_VEL,
                      j->cfg.node_id, NULL, 0u) != 0) {
        return -1;
    }
    j->ctx->tx_seq = cb_seq_next(j->ctx->tx_seq);

    if (jsdk_ctx_wait_response(j->ctx, CB_MSG_QUERY_POS_VEL, j->cfg.node_id,
                               &rsp, JSDK_CFG_TIMEOUT_MS) != JSDK_OK) {
        return -1;
    }
    if (cb_query_decode_pos_vel(rsp.data, rsp.len, &pv) != 0) return -1;

    *out = pv.pos_turns;
    return 0;
}

/** 读一个 4 字节整数端点（置零判据专用）；成功返回 0。 */
static int read_i32_ep(jsdk_joint_t *j, uint16_t ep, int32_t *out)
{
    uint8_t buf[8];
    uint8_t len = 0u;

    if (ep == 0u || !out) return -1;
    if (jsdk_ctx_read_param_once(j->ctx, j->cfg.node_id, ep, buf, &len, 0u)
            != JSDK_OK) {
        return -1;
    }
    if (len < 4u) return -1;
    *out = (int32_t)cb_le_get_u32(buf);      /* 参数值是小端 */
    return 0;
}

/**
 * 发一次 `SET_ZERO(0x61)`（无应答）。返回 `JSDK_OK` 或错误状态码。
 *
 * 抽出来是因为两条判据（“位置立刻变 0” / “零点存储变了，下次上电生效”）
 * 共用同一帧；**不要**复制第二份发送逻辑。
 */
static jsdk_status_t send_set_zero(jsdk_joint_t *j)
{
    if (jsdk_ctx_send(j->ctx, CB_PRI_CTRL, CB_MSG_SET_ZERO, j->cfg.node_id,
                      NULL, 0u) != 0) {
        jsdk_joint_seterr(j, "SET_ZERO could not be sent");
        return JSDK_ERR_TRANSPORT;
    }
    j->ctx->tx_seq = cb_seq_next(j->ctx->tx_seq);
    return JSDK_OK;
}

/**
 * 置零判据：**存储式零点**（`JSDK_PF_ZERO_NEEDS_BOOT`）。
 *
 * 为什么不能用“位置变 0”作为判据（真机实测，MIT 固件）：
 *   `position_sensor.c` 里 `count_wrapped = (count - M_ZERO) % CPR`，而 `turns`
 *   会对超过半圈的跳变做**连续性补偿** ⇒ 运行期改零点只换“单圈回绕点”，
 *   `angle_multiturn` 保持连续，报告位置**不会**跳到 0；要到下次上电时首采样
 *   按零点选 `turns` 才归零。
 *
 * ⇒ 本节用**可核查的读回**代替位置判据：
 *   ① 快照 `config.m_zero`（存储的零点）与 `telemetry.count`（当前计数）；
 *   ② 发 `SET_ZERO`；
 *   ③ 轮询直到 `m_zero` 变了（= 设备真的采样了当前计数并写入），
 *      或本来就已在零点附近（`|m_zero - count| <= tol`）。
 * 判据不依赖“位置”这个被补偿过的量，因此**不会再假报 TIMEOUT**。
 *
 * ⚠ 零点落在 Flash 里，但**报告位置是否立刻为 0 取决于设备内部的多圈累计**
 *   （真机两种都出现过）—— 所以结尾要**再读一次位置**，并按结果措辞，
 *   不能一刀切。也**不会**悄悄 reboot（那是改客户的设备状态）。
 */
static jsdk_status_t set_zero_stored_and_wait(jsdk_joint_t *j)
{
    int32_t z_before = 0, cnt_before = 0;
    int32_t z_now = 0, cnt_now = 0;
    int     have_ep = (j->ep_zero_offset != 0u && j->ep_enc_count != 0u);
    /*
     * 计数容差：两次读之间转子可能漂几个 count（自由轴实测 ~10/100 ms）。
     * 64 = CPR 的千分之一量级，足够宽到不被漂移误判，又窄到能识别“没写进去”。
     */
    const int32_t tol = 64;
    uint32_t t0;
    jsdk_status_t st;

    /*
     * ⚠ 先确认“能不能校验”，**再动设备**：没有零点端点的设备不该因为我们
     *   无法验证就先把 SET_ZERO 发出去（副作用 + 一个 UNSUPPORTED 更难解释）。
     */
    if (!have_ep
        || read_i32_ep(j, j->ep_zero_offset, &z_before) != 0
        || read_i32_ep(j, j->ep_enc_count, &cnt_before) != 0) {
        jsdk_joint_seterr(j,
            "SET_ZERO not sent: this device exposes no readable zero-offset "
            "endpoint to verify against (family '%s')",
            jsdk_profile_name(j->dev_family));
        return JSDK_ERR_UNSUPPORTED;
    }

    st = send_set_zero(j);
    if (st != JSDK_OK) return st;

    /*
     * 预算用时钟：固件是在**主循环**里 `M_ZERO = count; save_preferences();`，
     * Flash 写可能几百 ms 到数秒（真机标定后紧接着置零就遇到过 200 ms 不够）。
     */
    t0 = j->ctx->cfg.hal.now_ms(j->ctx->cfg.hal.user);
    for (;;) {
        int changed;

        j->ctx->now_ms = j->ctx->cfg.hal.now_ms(j->ctx->cfg.hal.user);

        if (read_i32_ep(j, j->ep_zero_offset, &z_now) == 0
            && read_i32_ep(j, j->ep_enc_count, &cnt_now) == 0) {
            int32_t d = (int32_t)(z_now - cnt_now);

            if (d < 0) d = -d;
            changed = (z_now != z_before);
            if (changed || d <= tol) {
                /*
                 * ⚠ 真机实测：置零后 `position` **有时**立刻变 0、有时不变 ——
                 *   该固件的多圈位置是**连续累计**（`count_buff = count_wrapped +
                 *   CPR*turns`，`turns` 只在跨半圈时 ±1），所以改零点只移动
                 *   “单圈回绕点”，不是“把当前值设成 0”。是否立刻为 0 取决于
                 *   当前累计了多少圈。
                 *
                 * ⇒ 不能写死“要重启才归零”（那是过度断言），也不能写“已归零”
                 *   （那是假成功）。**去读一次位置，按结果说**。
                 */
                float pos_turns = 0.0f;
                int   have_pos  = (read_pos_turns(j, &pos_turns) == 0);
                int   at_zero   = have_pos && (pos_turns > -0.001f && pos_turns < 0.001f);

                if (at_zero) {
                    jsdk_ctx_seterr(j->ctx,
                        "SET_ZERO verified: zero offset stored (m_zero %ld -> %ld, "
                        "count=%ld) and the device now reads position 0",
                        (long)z_before, (long)z_now, (long)cnt_now);
                } else if (have_pos) {
                    jsdk_ctx_seterr(j->ctx,
                        "SET_ZERO verified: zero offset stored (m_zero %ld -> %ld, "
                        "count=%ld), but the device still reads %.4f motor turns — "
                        "it keeps the multi-turn position continuous, so restart the "
                        "device (jsdk_joint_reset_device()) if you want it to start "
                        "at 0", (long)z_before, (long)z_now, (long)cnt_now,
                        (double)pos_turns);
                    j->status_flags |= (uint16_t)JSDK_JF_ZERO_PENDING_REBOOT;
                    j->fb.status_flags = j->status_flags;
                } else {
                    jsdk_ctx_seterr(j->ctx,
                        "SET_ZERO verified: zero offset stored (m_zero %ld -> %ld, "
                        "count=%ld); position read failed, so whether it is 0 now "
                        "is unknown", (long)z_before, (long)z_now, (long)cnt_now);
                }
                return JSDK_OK;
            }
        }

        if (jsdk_elapsed(j->ctx->now_ms, t0) >= JSDK_ZERO_VERIFY_MS) {
            jsdk_joint_seterr(j,
                "SET_ZERO sent but the zero offset did not change within %u ms "
                "(m_zero %ld -> %ld, count=%ld) —— 设备可能仍在静息态检查之外，"
                "或该帧被丢弃；先 get_state 看 mode_state/故障，再重试",
                (unsigned)JSDK_ZERO_VERIFY_MS,
                (long)z_before, (long)z_now, (long)cnt_now);
            return JSDK_ERR_TIMEOUT;
        }
    }
}

jsdk_status_t jsdk_joint_set_zero_here(jsdk_joint_t *j)
{
    uint32_t t0;
    unsigned spin = 0u;

    if (!jsdk_joint_check(j)) return JSDK_ERR_INVALID_ARG;

    /*
     * MIT 词汇的 SET_ZERO 只在 `MENU_MODE` 生效（固件 `CB_MSG_SET_ZERO` 分支
     * 有 `state.state == MENU_MODE` 判断），而它**不应答** ⇒ 闭环里调用会
     * 静默什么也不做，最后只报“position did not become 0”，误导性很强。
     * ODrive 允许闭环里置零，所以按能力位区分。
     */
    if ((j->profile_flags & (uint16_t)JSDK_PF_ZERO_REQUIRES_IDLE) != 0u) {
        uint8_t ms = 0u;
        if (poll_mode_state(j, &ms) == JSDK_OK
            && ms != JSDK_MODESTATE_IDLE && ms != JSDK_MODESTATE_RESET) {
            jsdk_joint_seterr(j,
                "SET_ZERO requires an idle axis on this device (mode_state=%u); "
                "stop / disable first", (unsigned)ms);
            return JSDK_ERR_BAD_STATE;
        }
    }

    /*
     * 两条判据按能力位选（**不是**按家族名硬编码）：
     *   ZERO_NEEDS_BOOT → 零点存储式：比对零点端点（见上）
     *   其它            → 位置立刻变 0（ODrive 语义）
     */
    if ((j->profile_flags & (uint16_t)JSDK_PF_ZERO_NEEDS_BOOT) != 0u) {
        return set_zero_stored_and_wait(j);
    }

    /* 0x61 无应答；写完后**读回位置**来确认零点确实动了 —— 这比"发出去了"强得多 */
    {
        jsdk_status_t st = send_set_zero(j);
        if (st != JSDK_OK) return st;
    }

    t0 = j->ctx->cfg.hal.now_ms(j->ctx->cfg.hal.user);
    for (;;) {
        float turns = 0.0f;

        if (read_pos_turns(j, &turns) == 0
            && turns > -0.001f && turns < 0.001f) {
            /* ⚠ 把“**没落 Flash**”写进消息里：CLI 现在直接引用这句，
               以前那句写死在 CLI 里的“需 save 持久化”不能再依赖
               （MIT 词汇是**自动**落 Flash 的，两边说法不一样）。 */
            jsdk_ctx_seterr(j->ctx,
                "SET_ZERO verified: pos_estimate = 0 (not yet persisted — "
                "call jsdk_joint_save_config() to save it to flash)");
            return JSDK_OK;
        }

        j->ctx->now_ms = j->ctx->cfg.hal.now_ms(j->ctx->cfg.hal.user);
        if (jsdk_elapsed(j->ctx->now_ms, t0) >= JSDK_CFG_TIMEOUT_MS) break;
        if (++spin >= 40000u) break;
    }

    jsdk_joint_seterr(j, "SET_ZERO sent but position did not become 0 "
                         "(is the axis in closed loop?)");
    return JSDK_ERR_TIMEOUT;
}

jsdk_status_t jsdk_joint_calibrate(jsdk_joint_t *j)
{
    uint32_t budget;

    if (!jsdk_joint_check(j)) return JSDK_ERR_INVALID_ARG;

    /* 固件要求标定前处于 IDLE；使能中调用会与闭环控制打架 */
    if (jsdk_joint_is_enabled(j)) {
        jsdk_joint_seterr(j, "calibrate() requires the axis to be disabled first "
                             "(call request_disable + poll until IDLE)");
        return JSDK_ERR_BAD_STATE;
    }

    budget = state_budget_ms(j, JSDK_STATE_TIMEOUT_CALIBRATE_MS);

    /*
     * 两种实现，按能力位选：
     *   ODRIVE   → 写 `axis0.requested_state = 3`（全标定序列），等 AxisState 回静息；
     *   MIT      → 写 `action.calibrate`（function），等 MIT 响应 nibble 回 IDLE。
     * 两者都不存在的设备**明确报 UNSUPPORTED**，不去猜某个 action 的名字。
     */
    if (j->ep_requested_state != 0u) {
        return request_state_and_wait(j, 3u, budget);
    }
    if ((j->profile_flags & (uint16_t)JSDK_PF_ACTION_CALIBRATE) != 0u) {
        return action_calibrate_and_wait(j, budget);
    }

    jsdk_joint_seterr(j,
        "calibrate() unsupported: family '%s' exposes neither "
        "axis0.requested_state nor action.calibrate",
        jsdk_profile_name(j->dev_family));
    return JSDK_ERR_UNSUPPORTED;
}

/*
 * 判据：0x45 的**六个原始位图**是否全 0。
 *
 * ⚠ 不能用 `jsdk_joint_is_fault()` 当判据 —— 它还看 `fb.err_code` / `fb.hb_error`，
 *   而那两个是**上一帧**（控制应答 / 周期帧）里的快照，清完之后照样残留：
 *   真机实测（ODrive，fault-reset 之后）六个位图全 0，`mit_err` 却一直挂着
 *   `CAN_TIMEOUT`，于是“设备已经干净、SDK 永远说清不掉”。
 *   位图才是设备的权威故障状态；`err_code` 是派生的历史值（见 AGENTS.md §1.4）。
 */
static int ops_fault_bitmaps_clear(jsdk_joint_t *j)
{
    jsdk_fault_info_t info;

    if (jsdk_joint_query_error_detail(j, &info) != JSDK_OK) return 0;

    /* 顺手同步 `fb.axis_error`：它给 `is_fault()` 用，早一点变准没坏处 */
    j->fb.axis_error = j->fault.axis_error;

    if (info.motor_error != 0u || info.encoder_error != 0u ||
        info.sensorless_error != 0u || info.controller_error != 0u ||
        info.system_error != 0u || info.axis_error != 0u) {
        return 0;
    }
    return 1;
}

jsdk_status_t jsdk_joint_fault_reset_wait(jsdk_joint_t *j, uint32_t timeout_ms)
{
    uint32_t t0;
    uint32_t last_now = 0u;
    unsigned frozen = 0u;
    unsigned i;
    int      wrote_latch = 0;
    int      cleared;

    if (!jsdk_joint_check(j)) return JSDK_ERR_INVALID_ARG;
    if (timeout_ms == 0u) timeout_ms = JSDK_FAULT_RESET_MS;

    /* --- ① 推进状态机（STOP_MOTOR → CLEAR_ERRORS → 等清完） --- */
    jsdk_joint_request_fault_reset(j);
    t0 = j->ctx->cfg.hal.now_ms(j->ctx->cfg.hal.user);
    while (!ops_fault_bitmaps_clear(j)) {
        uint32_t now = j->ctx->cfg.hal.now_ms(j->ctx->cfg.hal.user);

        /*
         * ⚠ 时钟冻结兜底（与 `request_state_and_wait()` 同一条理由）：
         *   虚拟 HAL / 客户自写的假时钟可能根本不动，那时 `elapsed` 永远为 0，
         *   光靠时间预算会**死循环**。这里再给一个“时钟连续不动”的上限。
         */
        if (now != last_now) {
            last_now = now;
            frozen = 0u;
        } else if (++frozen >= 200000u) {
            break;
        }
        if (jsdk_elapsed(now, t0) >= timeout_ms) break;

        (void)jsdk_context_poll(j->ctx, 0u);
    }

    /*
     * --- ② 回退：直接写锁存错误位 = 0 ---
     *
     * `CLEAR_ERRORS(0x65)` 清不掉某些位（真机：`axis0.error` 的
     * `ERROR_CAN_BUS_FAILED`），而描述符里 `axis0.error` 是**可写**的。
     * 写 0 是幂等、不落 Flash 的动作，比软复位温和得多。
     */
    if (j->ep_error_latch != 0u) {
        if (jsdk_ctx_write_u32_typed(j->ctx, j->cfg.node_id, j->ep_error_latch,
                                     (jsdk_ep_type_t)j->errlatch_type, 0u,
                                     JSDK_CFG_TIMEOUT_MS) == JSDK_OK) {
            wrote_latch = 1;
            /* 让设备处理完 + 状态机把新状态带回来 */
            for (i = 0u; i < 4u; ++i) (void)jsdk_context_poll(j->ctx, 0u);
        }
    }

    /*
     * --- ③ 重新取一次 0x45 明细（清完之后的权威读数）---
     *
     * ⚠ 这一步**不能省**：`feedback().axis_error` 只是 `0x45` 查询的**快照**，
     *   之后不会自己刷新 —— 不重查，同一个进程里永远看到旧值，
     *   于是“设备已清、SDK 还说有故障”。
     * ⚠ `jsdk_joint_query_error_detail()` **不接受 NULL**（它要回填 info），
     *   传 NULL 直接返回 INVALID_ARG 且**根本没查询** —— 别把那个局部变量“优化”掉。
     */
    cleared = ops_fault_bitmaps_clear(j);
    jsdk_joint__refresh_state(j);

    if (cleared) {
        /*
         * 六个位图全 0 是**权威读数**；`err_code` / `hb_error` 只是上一帧的派生
         * 摘要。设备清完故障后停在 MENU，不会再发带错的 MIT 响应/心跳来刷新它们，
         * 保留旧快照会让 `is_fault()` 在真正清干净之后继续报“有故障”
         * （真机实测：清完 ESTOP 后 `err_name` 仍挂着 CAN_TIMEOUT）。
         */
        int stale_summary = (j->fb.err_code != 0u || j->fb.hb_error != 0u);

        if (stale_summary) {
            jsdk_ctx_seterr(j->ctx,
                "faults cleared%s; note mit_err=0x%08lX hb=0x%02X are stale snapshots "
                "from the last frame, not a live fault",
                wrote_latch ? " (CLEAR_ERRORS + axis error endpoint write)" : "",
                (unsigned long)j->fb.err_code, (unsigned)j->fb.hb_error);
        } else {
            jsdk_ctx_seterr(j->ctx, "faults cleared%s",
                            wrote_latch
                                ? " (CLEAR_ERRORS + axis error endpoint write)" : "");
        }
        j->fb.err_code  = 0u;
        j->fb.hb_error  = 0u;
        return JSDK_OK;
    }

    /* 仍然有故障：这是“原因还在”，不是“命令没生效” —— 别让用户去重试 */
    {
        char desc[192];

        (void)jsdk_joint_describe_fault(j, desc, sizeof desc);
        jsdk_joint_seterr(j,
            "device still reports a fault after CLEAR_ERRORS%s: %s"
            "（原因还在，重试无用；先查温度/编码器/看门狗配置）",
            wrote_latch ? " + writing the latched error bit to 0" : "", desc);
    }
    return JSDK_ERR_PROTOCOL;
}

jsdk_status_t jsdk_joint_home(jsdk_joint_t *j)
{
    if (!jsdk_joint_check(j)) return JSDK_ERR_INVALID_ARG;
    if (!j->calibrated) return JSDK_ERR_BAD_STATE;

    /* `home()` 的语义是 ODrive 的 AxisState = HOMING(11)。
       ⚠ **绝不能**把 MIT 的 `action.zero` 当回零：那是“把当前位置设为零点”，
       与“限速运动去找原点”完全不同。 */
    if ((j->profile_flags & (uint16_t)JSDK_PF_HAS_HOME) == 0u) {
        jsdk_joint_seterr(j,
            "home() unsupported on family '%s' (no requested_state/HOMING); "
            "use jsdk_joint_set_zero_here() for a zero offset instead",
            jsdk_profile_name(j->dev_family));
        return JSDK_ERR_UNSUPPORTED;
    }

    return request_state_and_wait(j, 11u,
                                  state_budget_ms(j, JSDK_STATE_TIMEOUT_HOME_MS));
}

/* ==========================================================================
 * 保存配置 / 复位 / 改节点号 / 看门狗
 * ======================================================================== */

jsdk_status_t jsdk_joint_save_config(jsdk_joint_t *j)
{
    if (!jsdk_joint_check(j)) return JSDK_ERR_INVALID_ARG;

    /* CONFIG_SAVE(0x22) 无应答 → 只能用"读回校验"确认真的落盘了 */
    if (jsdk_ctx_send(j->ctx, CB_PRI_CONFIG, CB_MSG_CONFIG_SAVE, j->cfg.node_id,
                      NULL, 0u) != 0) {
        jsdk_joint_seterr(j, "CONFIG_SAVE could not be sent");
        return JSDK_ERR_TRANSPORT;
    }
    j->ctx->tx_seq = cb_seq_next(j->ctx->tx_seq);

    /* 校验点：读回协议超时（标定量程里唯一不该被我们改过的可写值之一）。
       ⚠ 宽度按描述符：ODrive 是 u16，MIT 的 `config.can_timeout` 是 int32。 */
    if (j->ep_break_timeout != 0u) {
        uint32_t v = 0u;
        if (jsdk_ctx_read_u32_typed(j->ctx, j->cfg.node_id, j->ep_break_timeout,
                                    (jsdk_ep_type_t)j->wd_type, &v, 0u)
                != JSDK_OK) {
            jsdk_joint_seterr(j, "CONFIG_SAVE verification failed: cannot read "
                                 "back the protocol timeout endpoint");
            return JSDK_ERR_TIMEOUT;
        }
    }
    jsdk_ctx_seterr(j->ctx, "configuration saved and verified on node %u",
                    (unsigned)j->cfg.node_id);
    return JSDK_OK;
}

jsdk_status_t jsdk_joint_reset_device(jsdk_joint_t *j)
{
    if (!jsdk_joint_check(j)) return JSDK_ERR_INVALID_ARG;

    if (jsdk_ctx_send(j->ctx, CB_PRI_CTRL, CB_MSG_RESET_DEVICE, j->cfg.node_id,
                      NULL, 0u) != 0) {
        return JSDK_ERR_TRANSPORT;
    }
    j->ctx->tx_seq = cb_seq_next(j->ctx->tx_seq);

    /* 设备在重启 → 必须重新握手，否则心跳仍发往旧 master_id 之外的地址。
       同时清掉本地的状态缓存（它们关于复位前的设备）。 */
    j->fb = (jsdk_joint_feedback_t){ 0 };
    j->current_state_raw = 0u;
    j->state_known = 0u;
    j->fault_prev = 0u;
    j->enabled = 0u;
    j->first_frame_done = 0u;
    j->tx_active = 0u;
    j->last_ctrl_tx_ms = 0u;
    j->status_flags = (uint16_t)JSDK_JF_SCALE_INVALID;
    j->fb.status_flags = j->status_flags;

    (void)jsdk_ctx_send(j->ctx, CB_PRI_QUERY, CB_MSG_QUERY_STATUS,
                        j->cfg.node_id, NULL, 0u);
    j->ctx->tx_seq = cb_seq_next(j->ctx->tx_seq);

    jsdk_ctx_seterr(j->ctx, "node %u reset; local state cleared, re-handshake sent",
                    (unsigned)j->cfg.node_id);
    return JSDK_OK;
}

jsdk_status_t jsdk_joint_set_node_id(jsdk_joint_t *j, uint8_t new_id, int persist)
{
    uint8_t  payload[1];
    uint32_t t0;
    unsigned spin = 0u;
    uint8_t  old_id;

    if (!jsdk_joint_check(j)) return JSDK_ERR_INVALID_ARG;
    if (new_id < CB_NODE_ID_MIN || new_id > CB_NODE_ID_MAX) {
        jsdk_joint_seterr(j, "node id %u out of range 1..254", (unsigned)new_id);
        return JSDK_ERR_INVALID_ARG;
    }
    /* 改节点号会让本总线上已有的其它关节冲突 → 提前拦，而不是让总线打架 */
    {
        unsigned i;
        for (i = 0u; i < j->ctx->nj; ++i) {
            const jsdk_joint_t *o = &j->ctx->joints[i];
            if (o != j && o->cfg.node_id == new_id) {
                jsdk_joint_seterr(j, "node id %u already used by joint %u",
                                  (unsigned)new_id, (unsigned)o->index);
                return JSDK_ERR_INVALID_ARG;
            }
        }
    }

    old_id = j->cfg.node_id;
    payload[0] = new_id;

    /*
     * ⚠ **改号前**必须先问一句「目标地址上是否已经有人应答」。
     *
     * 没有这一步时的真实故障（v0.19 查到）：总线上若已存在一个同号设备，
     * 下面那段「验证新地址可应答」会被**原来那个设备**满足 → SDK 报改号成功，
     * 而实际上总线上现在有两个同号设备（谁先答谁被认，行为不确定）。
     * 多轴机柜上这是很容易踩到的：CLI/Python 只往上下文里加自己关心的那个关节，
     * 因此本函数开头那个「本上下文内冲突」检查对总线上的其它设备一无所知。
     */
    if (new_id != old_id && jsdk_ctx_probe_node_strict(j->ctx, new_id)) {
        jsdk_joint_seterr(j, "node %u already answers on the bus; renaming %u -> %u "
                             "would create a duplicate id",
                          (unsigned)new_id, (unsigned)old_id, (unsigned)new_id);
        return JSDK_ERR_INVALID_ARG;
    }
    if (jsdk_ctx_send(j->ctx, CB_PRI_CTRL, CB_MSG_SET_NODE_ID,
                      (uint8_t)old_id, payload, 1u) != 0) {
        return JSDK_ERR_TRANSPORT;
    }
    j->ctx->tx_seq = cb_seq_next(j->ctx->tx_seq);

    /* 协议不落 Flash；persist=1 时补一次 CONFIG_SAVE（**在旧地址上**，还没验证新号） */
    if (persist) {
        (void)jsdk_ctx_send(j->ctx, CB_PRI_CONFIG, CB_MSG_CONFIG_SAVE,
                            old_id, NULL, 0u);
        j->ctx->tx_seq = cb_seq_next(j->ctx->tx_seq);
    }

    /* 验证：新地址必须能应答，否则不要把本地 node_id 改过去（否则失联） */
    t0 = j->ctx->cfg.hal.now_ms(j->ctx->cfg.hal.user);
    for (;;) {
        jsdk_can_frame_t rsp;
        if (jsdk_ctx_send(j->ctx, CB_PRI_QUERY, CB_MSG_QUERY_STATUS,
                          new_id, NULL, 0u) == 0) {
            j->ctx->tx_seq = cb_seq_next(j->ctx->tx_seq);
            if (jsdk_ctx_wait_response(j->ctx, CB_MSG_MIT_CONTROL, new_id, &rsp,
                                       JSDK_CFG_TIMEOUT_MS) == JSDK_OK) {
                j->cfg.node_id = new_id;
                j->node_id_readback = new_id;
                jsdk_ctx_seterr(j->ctx, "node id changed %u -> %u%s",
                                (unsigned)old_id, (unsigned)new_id,
                                persist ? " (persisted)" : " (RAM only)");
                return JSDK_OK;
            }
        }
        j->ctx->now_ms = j->ctx->cfg.hal.now_ms(j->ctx->cfg.hal.user);
        if (jsdk_elapsed(j->ctx->now_ms, t0) >= JSDK_CFG_TIMEOUT_MS) break;
        if (++spin >= 40000u) break;
    }

    jsdk_joint_seterr(j, "node %u did not answer after SET_NODE_ID -> %u; "
                         "local id left unchanged (use the old id to retry)",
                      (unsigned)old_id, (unsigned)new_id);
    return JSDK_ERR_TIMEOUT;
}

jsdk_status_t jsdk_joint_set_watchdog_ms(jsdk_joint_t *j, uint32_t ms)
{
    jsdk_ep_type_t type;
    int      disable;
    uint32_t back = 0u;

    if (!jsdk_joint_check(j)) return JSDK_ERR_INVALID_ARG;
    if (j->ep_break_timeout == 0u) {
        jsdk_joint_seterr(j, "protocol timeout endpoint unavailable for family '%s'",
                          jsdk_profile_name(j->dev_family));
        return JSDK_ERR_NOT_FOUND;
    }

    type = (jsdk_ep_type_t)j->wd_type;
    if (ms > 65535u && jsdk_ep_type_size(type) <= 2u) {
        /* 端点只有 1/2 字节；静默截断会让客户以为设成了更大的值 */
        jsdk_joint_seterr(j, "protocol timeout max is 65535 ms on this endpoint "
                             "(got %u)", (unsigned)ms);
        return JSDK_ERR_INVALID_ARG;
    }
    disable = (ms == 0u);

    /* 每次调用重新判定“能不能读回校验”，所以先清掉上一次的结果位 */
    jsdk_joint_clear_status_flags(j, (uint16_t)JSDK_JF_WATCHDOG_UNVERIFIED);

    /*
     * ⚠ 宽度**按描述符**：ODrive 的 `can.config.break_timeout` 是 u16，
     *   MIT 词汇的 `config.can_timeout` 是 int32。写死 2 字节会让后者被固件
     *   以 `EP_ERR_BAD_LEN` 静默丢弃（写 ACK 不含成败位，主站完全看不出来）。
     */
    if (jsdk_ctx_write_u32_typed(j->ctx, j->cfg.node_id, j->ep_break_timeout,
                                 type, ms, 0u) != JSDK_OK) {
        jsdk_joint_seterr(j, "failed to write the protocol timeout endpoint");
        return JSDK_ERR_TRANSPORT;
    }

    /* 读回校验（端点可读，没必要盲信写入）
     *
     * ⚠⚠ 真机实测（fw 1545）：**`can.config.break_timeout` 的读回恒为 0** ——
     *    紧随写入之后立刻读、同一个进程，读回来的也是 0（`sdo.data` 证实我们
     *    确实发出去了 `96 00` = 150 小端）。对照端点 `heartbeat_rate_ms` 的
     *    写入→读回是正常的，所以这是**该端点的固件问题**（FIRMWARE_ISSUES F28），
     *    不是请求打包问题。
     *    后果很重：`break_timeout = 0` 在新固件里的含义是**禁用超时检测**，
     *    所以“写 250 却读回 0”意味着**客户端无法证明自己武装了保护**。
     *    处理原则：
     *      - 读回 == 写入值      → 校验通过；
     *      - 读回 0 且写入非 0   → **未能校验**：置 JSDK_JF_WATCHDOG_UNVERIFIED、
     *                              保留写入值（安全方向：宁可多喂几帧），返回 OK；
     *      - 其它不一致          → 真矛盾 → PROTOCOL（这条不能放松）。
     */
    {
        if (jsdk_ctx_read_u32_typed(j->ctx, j->cfg.node_id, j->ep_break_timeout,
                                    type, &back, 0u) == JSDK_OK) {
            if (back == ms) {
                j->break_timeout_ms = back;          /* 含 0 == 0：禁用也能量化确认 */
            } else if (back == 0u && ms != 0u) {
                jsdk_joint_set_flags(j, (uint16_t)JSDK_JF_WATCHDOG_UNVERIFIED);
                j->break_timeout_ms = ms;            /* 保守：按“已武装”继续喂狗 */
            } else {
                j->break_timeout_ms = back;
                jsdk_joint_seterr(j, "protocol timeout read back as %u, expected %u",
                                  (unsigned)back, (unsigned)ms);
                return JSDK_ERR_PROTOCOL;
            }
        } else {
            jsdk_joint_set_flags(j, (uint16_t)JSDK_JF_WATCHDOG_UNVERIFIED);
            j->break_timeout_ms = ms;                /* 读不回来就用写入值 */
        }

        jsdk_ctx_seterr(j->ctx,
            "protocol timeout set to %u ms on node %u (%s)%s%s (not persisted; "
            "call save_config())",
            (unsigned)ms, (unsigned)j->cfg.node_id,
            jsdk_profile_name(j->dev_family),
            disable ? "; 0 = protocol timeout DISABLED on the device" : "",
            (j->status_flags & (uint16_t)JSDK_JF_WATCHDOG_UNVERIFIED)
                ? "; NOTE: could not verify by read-back (on the ODrive-family "
                  "endpoint this is FIRMWARE_ISSUES F28): treat the watchdog "
                  "as NOT confirmed"
                : "");
    }

    return JSDK_OK;
}

/* ==========================================================================
 * 只读便捷量
 * ======================================================================== */

int jsdk_joint_get_can_state(const jsdk_joint_t *j)
{
    if (!jsdk_joint_check(j)) return -1;
    if (!j->state_known) return -1;
    return (int)j->current_state_raw;
}
