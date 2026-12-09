/* ==========================================================================
 * jsdk_can_amalgam.h — CyberBeast CAN/CAN-FD 关节 SDK 的单文件头
 *
 * ⚠ **本文件由 tools/amalgamate.py 生成，请勿手工修改**。
 *    改代码请改 include/joint_sdk/ 下的原始头，然后重新生成：
 *        python tools/amalgamate.py <同样的 --with 选项>
 *
 * 用法（MCU / 单文件工程）：
 *     #include "jsdk_can_amalgam.h"   // 本文件
 *     再把 jsdk_can_amalgam.c 加进工程即可。
 *
 * 合并进来的公开头（顺序即原文件顺序）：
 *   - include/joint_sdk/joint_sdk.h
 *   - include/joint_sdk/jsdk_hal_builtin.h
 *
 * 许可证：专有（仅授权客户随产品分发）—— 与 include/ 下的原件一致。
 * ========================================================================== */

#ifndef JSDK_CAN_AMALGAM_H
#define JSDK_CAN_AMALGAM_H

#include <stddef.h>
#include <stdint.h>


/* ---------- include/joint_sdk/joint_sdk.h ---------- */
/**
 * @file    joint_sdk.h
 * @brief   CyberBeast Joint SDK — CYBERBEAST (CAN / CAN-FD) 后端公共 C ABI
 *
 * @details
 *  本头文件是 SDK 的**唯一**对外接口。它把 CyberBeast 固件的
 *  CYBERBEAST 协议（CAN ID 位域、定点打包、Classic/FD 分支、
 *  参数分段传输、JSON 描述符分块）全部隔离在内部，客户端只使用
 *  物理量（输出端 rad / rad/s / N·m）与关节级语义。
 *
 *  ⚠ 字节序提醒（若要直接用 `jsdk_ctx_write_param()` / SDO 缓冲区等裸字节接口）：
 *    控制帧与查询响应是**大端**；**参数值是小端**（固件 memcpy 主机序）。
 *    细节与真机实测证据见 `src/proto_cyberbeast/cb_frame.h` 的 `cb_le_*` 说明。
 *
 *  设计文档：docs/DESIGN.zh-CN.md
 *  协议细节：docs/PROTOCOL_NOTES.zh-CN.md
 *  移植指南：docs/PORTING.zh-CN.md
 *
 * @par 家族关系（重要）
 *  本库是 `jsdk_*` 家族的**第三个后端**：
 *      1 = IgH  EtherCAT   (EtherCAT_Master/joint-sdk)
 *      2 = SOEM EtherCAT   (SOEM/joint-sdk)
 *      3 = CYBERBEAST CAN   (本目录)
 *  三者**符号同名、互斥链接**。C 语言没有名字修饰，同名但 ABI 不同会导致
 *  **静默的**内存错配，因此：
 *    - 本库的文件名与其他两版故意不同（`libjsdk_can` / `jsdk_can.dll`）；
 *    - 头文件与库通过 JSDK_BACKEND_TAG 强制一致，不一致时编译报错；
 *    - 所有不透明/可见结构体首字段为魔数，jsdk_context_init() 运行期校验。
 *  **禁止**在同一进程内同时链接本库与 EtherCAT 版。
 *
 * @par 线程模型
 *  核心库**不创建任何线程**，不阻塞。调用者拥有循环：
 *    - 桌面/实时系统：jsdk_context_cycle_begin() → 读反馈/写目标 → jsdk_context_cycle_end()
 *    - 裸机 MCU    ：jsdk_context_poll()（等价于 begin + end）
 *  一个 `jsdk_context_t` 必须只被一个线程访问。
 *
 * @par 内存模型
 *  默认**零 malloc**：上下文与关节全部放在调用者提供的 jsdk_context_storage_t
 *  中（见 §5.5 设计文档）。堆模式 jsdk_context_create() 为独立可选文件，
 *  默认不编译。
 *
 * @par 许可证
 *  专有许可（Proprietary）。未经授权不得再分发。详见 LICENSE。
 */

/* ==========================================================================
 * 符号导出（JSDK_API）
 * --------------------------------------------------------------------------
 * 静态链接时此宏为空，**不改变任何调用方代码**。
 * 构建**共享库**（`JSDK_BUILD_SHARED=ON`；Python 绑定与桌面工具需要）时：
 *   - Windows：必须是 `__declspec(dllexport/dllimport)`，否则默认不导出；
 *   - GCC/Clang：用 `visibility("default")` 显式放行，其余符号保持 hidden
 *     —— 这正是"符号同名、互斥链接"那条家族约束所需要的：内部符号
 *     （`cb_*` 等）不应该与 EtherCAT 版后端在同一进程里撞名。
 *
 * 由构建系统定义 `JSDK_SHARED`（构建库自身）或 `JSDK_SHARED_IMPORT`
 * （使用库的一方）；两者都不定义时就是静态链接。
 * ========================================================================== */
#if defined(JSDK_SHARED)
#  if defined(_WIN32)
#    define JSDK_API __declspec(dllexport)
#  elif defined(__GNUC__) || defined(__clang__)
#    define JSDK_API __attribute__((visibility("default")))
#  else
#    define JSDK_API
#  endif
#elif defined(JSDK_SHARED_IMPORT)
#  if defined(_WIN32)
#    define JSDK_API __declspec(dllimport)
#  else
#    define JSDK_API
#  endif
#else
#  define JSDK_API
#endif

#ifndef JOINT_SDK_JOINT_SDK_H
#define JOINT_SDK_JOINT_SDK_H


#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 0. 后端标识与 ABI 守卫
 * ======================================================================== */

#define JSDK_BACKEND_TAG_CAN     3u            /**< 本后端的标签 */
#define JSDK_BACKEND_NAME_CAN    "cyberbeast-can"
#define JSDK_ABI_VERSION_CAN     0x00010000u   /**< 1.0.0 */

/**
 * 编译期 ABI 守卫。
 * 若调用者的构建系统同时定义了另一后端的标签（或直接链接了 EtherCAT 版），
 * 在此处失败，避免运行期静默错配。
 */
#if defined(JSDK_BACKEND_TAG) && (JSDK_BACKEND_TAG != JSDK_BACKEND_TAG_CAN)
#  error "joint_sdk.h(CAN): JSDK_BACKEND_TAG mismatch - this header belongs to the CYBERBEAST CAN backend (3). Do not mix with the IgH(1)/SOEM(2) EtherCAT backends."
#endif
#ifndef JSDK_BACKEND_TAG
#  define JSDK_BACKEND_TAG JSDK_BACKEND_TAG_CAN
#endif

/** @return 后端名，恒为 "cyberbeast-can"（用于运行期自检/日志）。 */
JSDK_API const char *jsdk_backend_name(void);

/** @return ABI 版本（JSDK_ABI_VERSION_CAN）。 */
JSDK_API uint32_t jsdk_abi_version(void);

/**
 * 结构体尺寸/对齐表，供 **FFI 绑定自检**（Python ctypes / C# / Rust）。
 *
 * @par 为什么绑定方一定需要它
 *  FFI 绑定必须**复刻**这些结构体的字段顺序与对齐。复刻错了不会报错，而是
 *  直接踩内存 —— 症状是"值偶尔不对"或随机崩溃，现场几乎查不出来。
 *  绑定方应在**导入时**逐项比对，不一致立刻抛"ABI 不匹配（哪个类型）"。
 *
 * @param count_out 输出：条目数（可为 NULL）
 * @return 静态表；永不返回 NULL
 *
 * @note 表**只增不改**：改动字段顺序必须同时改这里，而这会让所有绑定在导入时
 *       立刻失败 —— 这正是我们想要的信号（ABI 变了）。
 */
typedef struct {
    const char *name;    /**< 类型名（与 C 里的拼写一致） */
    uint32_t    size;    /**< sizeof(T) */
    uint32_t    align;   /**< 对齐（C99 下用 offsetof 技巧求得） */
} jsdk_abi_type_t;

/**
 * 返回公共结构体的 `sizeof`/对齐表（**ABI 自检**用；表是静态的，不要 free）。
 *
 * 用途：语言绑定/工具在**加载时**比对，把“库与头文件版本不一致”当场报出来，
 * 而不是等到某个字段读出垃圾值。`count_out` 可传 `NULL`。
 */
JSDK_API const jsdk_abi_type_t *jsdk_abi_types(size_t *count_out);

/* ==========================================================================
 * 1. 状态码（与 EtherCAT 版数值对齐，便于客户迁移）
 * ======================================================================== */

typedef enum {
    JSDK_OK              =  0,
    JSDK_ERR_INVALID_ARG = -1,
    JSDK_ERR_NO_MEMORY   = -2,
    JSDK_ERR_NOT_FOUND   = -3,
    JSDK_ERR_BAD_STATE   = -4,
    JSDK_ERR_TRANSPORT   = -5,   /**< 链路/HAL 层错误（原 JSDK_ERR_ECRT 语义泛化） */
    JSDK_ERR_UNSUPPORTED = -6,
    JSDK_ERR_TIMEOUT     = -7,   /**< CAN 扩展：等待响应/状态变化超时 */
    JSDK_ERR_PROTOCOL    = -8,   /**< CAN 扩展：对端返回非法/错误码（见 QUERY_ERROR） */
    JSDK_ERR_BUSY        = -9,   /**< CAN 扩展：TX 队列满 / 请求进行中 */
    JSDK_ERR_PARSE       = -10   /**< 描述符 JSON 解析失败 / 超出上限 */
} jsdk_status_t;

/** 源码兼容别名（EtherCAT 版使用此名）。 */
#define JSDK_ERR_ECRT JSDK_ERR_TRANSPORT

/* ==========================================================================
 * 2. 传输层 HAL —— MCU 客户唯一需要实现的部分
 * ======================================================================== */

#define JSDK_FRAME_FD  0x01u   /**< 帧为 CAN FD */
#define JSDK_FRAME_BRS 0x02u   /**< 数据段变速（仅 CAN FD 有效） */
#define JSDK_FRAME_EXT 0x04u   /**< 扩展帧；本协议**恒为 1** */

/** 一帧 CAN / CAN-FD 数据。id 为非 RTR 帧 ID（29-bit，无需左移）。 */
typedef struct {
    uint32_t id;       /**< 29-bit 扩展 ID（本协议始终使用） */
    uint8_t  len;      /**< 0..8 (Classic) / 0..64 (FD) */
    uint8_t  flags;    /**< JSDK_FRAME_* 位掩码 */
    uint8_t  data[64]; /**< 载荷 */
} jsdk_can_frame_t;

/** on_error 的 kind 取值。 */
typedef enum {
    JSDK_BUS_ERR_NONE      = 0,
    JSDK_BUS_ERR_TX_FAIL   = 1,   /**< 发送失败（无 ACK / 队列满） */
    JSDK_BUS_ERR_RX_OVERRUN= 2,   /**< 接收溢出，可能丢帧 */
    JSDK_BUS_ERR_WARNING   = 3,   /**< 错误警告（error-warning） */
    JSDK_BUS_ERR_PASSIVE   = 4,   /**< error-passive */
    JSDK_BUS_ERR_BUS_OFF   = 5,   /**< bus-off，需硬件/驱动恢复 */
    JSDK_BUS_ERR_OTHER     = 255
} jsdk_bus_error_t;

/** HAL 自报的链路状态位（bus_status 回调，可选）。 */
#define JSDK_HAL_BUS_OK         0x00000001u
#define JSDK_HAL_BUS_ERROR_WARN 0x00000002u
#define JSDK_HAL_BUS_ERROR_PASS 0x00000004u
#define JSDK_HAL_BUS_OFF        0x00000008u
#define JSDK_HAL_LISTEN_ONLY    0x00000010u

/**
 * 传输层抽象。SDK 内部**不做任何平台 #ifdef**，所有平台差异由此结构体注入。
 *
 * @par 契约
 *  - `send` / `recv` 必须**非阻塞**：SDK 保证不在 cycle 内阻塞等待。
 *  - `send` 返回非 0 时 SDK 会记账（tx_failed）并在下一周期重试，不会中止循环。
 *  - `recv` 应逐帧返回；一周期内 SDK 会反复调用直到返回 0（有内部上限）。
 *  - `now_ms` 必须单调递增；溢出按 uint32_t 回绕处理（SDK 内部使用无符号差值）。
 *  - 本结构体在 jsdk_context_init() 时被**复制**，之后调用者可丢弃。
 */
typedef struct {
    void *user;   /**< 回调透传指针 */

    /** 发送一帧。@return 0 = 已发出/已入队；非 0 = 失败或忙。 */
    int (*send)(void *user, const jsdk_can_frame_t *f);

    /** 接收一帧。@return 1 = 取到；0 = 当前无帧；<0 = 链路错误。 */
    int (*recv)(void *user, jsdk_can_frame_t *f);

    /** 单调毫秒时钟（看门狗/超时/新鲜度均基于此）。 */
    uint32_t (*now_ms)(void *user);

    /** 可选（可为 NULL）：链路错误通知。 */
    void (*on_error)(void *user, int kind, uint32_t detail);

    /** 可选（可为 NULL）：填充 JSDK_HAL_BUS_* 位；@return 0 = 成功。 */
    int (*bus_status)(void *user, uint32_t *flags);
} jsdk_can_hal_t;

/* ==========================================================================
 * 3. 控制模式与关节状态
 * ======================================================================== */

/**
 * 控制模式。
 *  - MIT(4) 与固件 ModeState nibble 对齐（固件 MODE_MIT = 4）。
 *  - CSP/CSV/CST 沿用 EtherCAT 家族数值，使客户代码可移植；CAN 侧分别映射到
 *    固件 POS_CONTROL(0x01) / VEL_CONTROL(0x02) / TORQUE_CONTROL(0x03)。
 *    注意线上单位不同（度 / RPM / A），SDK 负责换算。
 */
typedef enum {
    JSDK_MODE_MIT     =  4,
    JSDK_MODE_CSP     =  8,   /**< → POS_CONTROL(0x01) */
    JSDK_MODE_CSV     =  9,   /**< → VEL_CONTROL(0x02) */
    JSDK_MODE_CST     = 10,   /**< → TORQUE_CONTROL(0x03) */
    JSDK_MODE_CURRENT = 11    /**< CAN 扩展 → CURRENT_CONTROL(0x04)，不喂看门狗，见 §2.5 */
} jsdk_mode_t;

/**
 * 关节状态。枚举名沿用 EtherCAT 家族以利源码迁移；CAN 语义映射见
 * docs/DESIGN.zh-CN.md §5.6。
 */
typedef enum {
    JSDK_AXIS_UNKNOWN = 0,
    JSDK_AXIS_SWITCH_ON_DISABLED,   /**< CAN: IDLE */
    JSDK_AXIS_READY_TO_SWITCH_ON,   /**< CAN: CALIBRATING / 使能过渡中 */
    JSDK_AXIS_SWITCHED_ON,          /**< CAN: 已闭环但尚无控制帧（瞬态） */
    JSDK_AXIS_OPERATION_ENABLED,    /**< CAN: 闭环执行中，配合 mode 区分 */
    JSDK_AXIS_FAULT
} jsdk_axis_state_t;

/** 固件 ModeState nibble 原始值（jsdk_joint_get_mode_state()）。 */
typedef enum {
    JSDK_MODESTATE_RESET       = 0,
    JSDK_MODESTATE_CALIBRATING = 1,
    JSDK_MODESTATE_IDLE        = 2,
    JSDK_MODESTATE_CLOSED_LOOP = 3,
    JSDK_MODESTATE_MIT         = 4,
    JSDK_MODESTATE_POSITION    = 5,
    JSDK_MODESTATE_VELOCITY    = 6,
    JSDK_MODESTATE_TORQUE      = 7
} jsdk_modestate_t;

/**
 * 设备词汇/语义家族（`jsdk_joint_get_device_family()`）。
 *
 * JointSDK 的 L3 只依赖"语义"（齿比、力矩常数、MIT 量程、状态、标定）；不同固件
 * 把这些语义放在不同的端点名下。本枚举标识**实际解析到的家族**：
 *
 * | 值 | 端点词汇 | 状态来源 | 标定方式 |
 * |---|---|---|---|
 * | `ODRIVE` | `axis0.motor.config.*` 等 | `axis0.current_state` | `requested_state = 3/11` |
 * | `CYBERBEAST_MIT` | 扁平 `config.*` / `action.*` | MIT 响应/心跳 nibble | `action.calibrate` |
 *
 * `AUTO` 主要用于**输入**（`jsdk_joint_set_device_family()` 的默认值 = 按描述符
 * 自动识别）。`jsdk_joint_get_device_family()` 在描述符解析完成后不会返回它；
 * 只有在**描述符还没有**而无法判定时才会返回 `AUTO`（此时调用方不得猜位图语义）。
 *
 * @note 新增家族（例如 moteus）时**只追加枚举值**，并在
 *       `src/core/jsdk_profile.c` 的候选路径表里追加一行；L3 其余代码只读能力位。
 */
typedef enum {
    JSDK_DEVFAMILY_AUTO          = 0,  /**< 自动识别（输入专用） */
    JSDK_DEVFAMILY_ODRIVE        = 1,  /**< ODrive / CYBERBEAST 原生词汇 */
    JSDK_DEVFAMILY_CYBERBEAST_MIT = 2  /**< mini-cheetah 派生固件（扁平端点名） */
} jsdk_devfamily_t;

/* ==========================================================================
 * 4. 关节状态标志位（粘滞，需显式清除）
 * ======================================================================== */

#define JSDK_JF_TARGET_REJECTED  0x0001u  /**< 曾因越界拒绝目标位置 */
#define JSDK_JF_SAFE_FRAME_SENT  0x0002u  /**< 曾在本周期改发安全帧 */
#define JSDK_JF_WATCHDOG_RISK    0x0004u  /**< 控制周期接近 break_timeout */
#define JSDK_JF_FEEDBACK_STALE   0x0008u  /**< 反馈超时（age_ms 超阈值） */
#define JSDK_JF_TX_FAILED        0x0010u  /**< HAL send 连续失败 */
#define JSDK_JF_SCALE_INVALID    0x0020u  /**< 未取得标定参数，物理量 API 不可用 */
#define JSDK_JF_WATCHDOG_UNVERIFIED 0x0040u
                                         /**< 写 `can.config.break_timeout` 后**读回不符**
                                              （真机 F28：该端点读回恒为 0）。
                                              SDK 已按**写入值**保守处理（宁可多喂几帧），
                                              但调用方**不得**把它当作“已武装”的证据。
                                              由每次 `jsdk_joint_set_watchdog_ms()`
                                              重新判定（成功即清除）。 */

#define JSDK_JF_TORQUE_LIM_UNSET 0x0080u
                                         /**< POS/VEL 模式的**力矩上限从未设置**，且
                                              设备也没读回 `current_lim` 可供兜底
                                              —— SDK 用了保守默认值发了帧。
                                              ⚠ 必须处理：CSP/CSV 帧里的该字段会
                                              **无条件覆盖**固件 `motor.config.torque_lim`，
                                              若发 0 则该轴**不出力且不报错**。
                                              调 `jsdk_joint_set_torque_limit_Nm()` 清除。 */

#define JSDK_JF_ZERO_PENDING_REBOOT 0x0100u
                                         /**< `jsdk_joint_set_zero_here()` **已完成**
                                              （零点端点读回已变，设备侧确实记下了），
                                              但**读到的位置还不是 0**。

                                              该固件的多圈位置是**连续累计**（改零点只移动
                                              单圈回绕点），所以置零后位置是否立刻为 0
                                              取决于累计了多少圈 —— 实测两种都出现过。
                                              ⇒ 要位置从 0 开始需重启设备
                                              （SDK **不会**自动重启）。 */

#define JSDK_JF_SCALE_FALLBACK  0x0200u
                                         /**< MIT 词汇的 MIT 位域量程端点读到 **0**，
                                              已按固件 `cb_mit_range()` 的线上常量兜底
                                              （固件 1.0.7 起的契约，主站必须同规则）：
                                                - `config.p_max == 0` ⇒ **软限位关闭**
                                                  （出厂默认），16-bit 位置位域按
                                                  ±12.5 rad 编解码；
                                                - `v_max / kp_max / kd_max == 0` ⇒ 按 1.0。
                                              未置位 = 至少一个量程真的读到了正值。
                                              ⚠ 兜底是**设备真实行为**，不是猜测；但
                                              “软限位关闭”意味着超出 ±12.5 rad 的目标会被
                                              线上钳位（不是限位保护）。 */

/* ==========================================================================
 * 5. 不透明句柄与上下文存储
 * ======================================================================== */

typedef struct jsdk_context jsdk_context_t;
typedef struct jsdk_joint   jsdk_joint_t;

#ifndef JSDK_MAX_JOINTS_STATIC
#  define JSDK_MAX_JOINTS_STATIC 8u
#endif

/**
 * 与 JSDK_MAX_JOINTS_STATIC 匹配的上下文最大字节数（编译期固定）。
 *
 * ⚠ 这个值是**实测得出**的，不是拍脑袋：x86-64 / MinGW 下
 *   `sizeof(jsdk_joint_t) = 592`（含反馈 112 + 目标 88 + 8 个参数槽位 112 +
 *   端点 ID / 设备 profile 能力位 …）
 *   `sizeof(cb_desc_fetch_t) = 728`（增量 JSON 解析器 + 传输状态机）
 *   ⇒ `sizeof(jsdk_context_t) = 6104`（8 个内嵌关节，v0.41 实测）。
 *   `src/core/jsdk_context.c` 里有编译期断言守住"实际大小 ≤ 本常量"，
 *   所以结构体一旦变大而这里没跟着改，**编译就会失败**（而不是静默写溢出
 *   调用者的静态存储 —— 那是最危险的一类回归）。
 *   测试 `tests/test_joint.c` 的 `[2]` 会把这个实测值打印出来，便于随时复核。
 *
 * 历史：6144 → **7168**（v0.41 加入设备 profile 能力位，并为后续厂商
 *       —— 例如 moteus —— 预留空间）。只增不减。
 *
 * RAM 敏感时：把 `JSDK_MAX_JOINTS_STATIC` 调小（例如 4 → 约 3.6 KB），
 * 两个宏必须一起改。
 */
#ifndef JSDK_CONTEXT_MAX_SIZE
#  define JSDK_CONTEXT_MAX_SIZE 7168u
#endif

/**
 * 零 malloc 模式下的上下文存储。用法：
 * @code
 *   static jsdk_context_storage_t s_ctx_store;
 *   jsdk_context_init((jsdk_context_t *)&s_ctx_store, &cfg);
 * @endcode
 */
typedef union {
    uint64_t _align;
    uint8_t  bytes[JSDK_CONTEXT_MAX_SIZE];
} jsdk_context_storage_t;

/* ==========================================================================
 * 5.5 描述符策略与端点类型（前向定义；相关函数见 §18）
 * ------------------------------------------------------------------------
 * CYBERBEAST 的端点 ID 由固件 JSON 描述符的**声明顺序**决定，实测跨固件版本
 * 漂移率 86%（v8 594 个端点 vs 0.5.13 480 个；471 个共有路径中 405 个 ID 不同）。
 * 因此 SDK **不内置任何静态端点表**：连接时从设备下载 JSON 描述符并动态解析，
 * 从根本上消除 ID 漂移问题。
 *
 * 代价（集成时必须纳入设计，详见 docs/DESIGN.zh-CN.md §6.6）：
 *   - 描述符实测 41029 字节。CAN FD 需 1 + 662 帧（约 0.1~0.2 s）；
 *     Classic 1 Mbps 需 1 + 6839 帧（约 1~2 s）；
 *   - 全量保留端点表约需 24.9 KB RAM（594 端点）。RAM 受限时改用
 *     JSDK_DESC_RETAIN_FILTERED + filter_paths，典型 < 1 KB。
 * ======================================================================== */

/**
 * 描述符获取方式。
 *
 * 通用规则：**只要描述符已存在**（经 jsdk_context_desc_import() 或
 * jsdk_context_desc_import_raw() 提供），configure() 就**不会再下载**，与 mode 无关。
 * 因此典型启动流程是：先试缓存导入，失败则不导入，让 configure() 去下载。
 */
typedef enum {
    JSDK_DESC_DYNAMIC    = 0,  /**< 默认：描述符尚不存在时向设备下载并解析 */
    JSDK_DESC_FROM_CACHE = 1   /**< 强制不下载：configure() 时若描述符仍不存在，
                                    返回 JSDK_ERR_BAD_STATE（用于保证启动时间或离线场景） */
} jsdk_desc_mode_t;

/** 端点表保留策略。 */
typedef enum {
    JSDK_DESC_RETAIN_ALL      = 0,  /**< 默认：保留全部端点（约 24 KB；桌面 / CLI） */
    JSDK_DESC_RETAIN_FILTERED = 1   /**< 只保留 filter_paths 命中的端点（MCU，典型 < 1 KB） */
} jsdk_desc_retain_t;

/**
 * 描述符获取与解析配置。
 *
 * filter_paths 匹配规则（仅 JSDK_DESC_RETAIN_FILTERED 使用）：
 *   - 精确匹配："axis0.motor.config.gear_ratio"
 *   - 前缀匹配（推荐）：以 '*' 结尾，如 "axis0.controller.config.mit_max_*"
 *   - 段前缀：以 '.' 结尾，如 "axis0.motor.config."
 *   - 全保留："*"
 * 未命中的端点不进 arena（但仍被解析，用于 stop_when_satisfied 判定）。
 */
typedef struct {
    uint8_t  mode;                 /**< jsdk_desc_mode_t；默认 JSDK_DESC_DYNAMIC */
    uint8_t  retain;               /**< jsdk_desc_retain_t；默认 JSDK_DESC_RETAIN_ALL */
    uint8_t  share_by_crc;         /**< 默认 1：同一总线上 (fw, crc) 相同的节点只下载一次 */
    uint8_t  stop_when_satisfied;  /**< 默认 1：filter 全部命中即提前终止下载。
                                        ⚠ 仅当**所有** filter 都是精确路径时才会生效；
                                        §10 通配/前缀 filter 下不提前终止，否则会静默丢字段。
                                        实际是否启用见 cb_desc_fetch_result_t.stop_allowed */
    uint16_t max_endpoints;        /**< 解析上限（防异常固件），0 = 2048 */
    uint16_t max_path_len;         /**< 单条路径长度上限（含 '\0'），0 = 128 */
    uint32_t timeout_ms;           /**< **静默（卡死）预算**：多久没有新字节就算失败，0 = 5000。
                                        ⚠ 不是“总时长”：描述符是**流式**的，同一个
                                        38433 B 的描述符 FD 是 1+662 帧、**Classic 是
                                        1+6906 帧（10.4 倍）**；按总时长算会在 Classic
                                        下把一条一直在推进的流误判成超时（真机实测：
                                        85% 处被 3000 ms 预算截断）。另有一条
                                        `JSDK_DESC_TOTAL_MAX_MS`(120 s) 总时长兜底。 */
    const char *const *filter_paths; /**< RETAIN_FILTERED 时必须提供 */
    unsigned filter_count;
    void    *arena;                /**< 解析区，**必需**：本 SDK 不做堆分配。
                                        NULL 时 configure() 返回 JSDK_ERR_INVALID_ARG。
                                        ⚠ 与本配置结构体**同寿命**：上下文会往里写 arena_used */
    size_t   arena_size;           /**< 解析区字节数；不足时 configure() 返回 JSDK_ERR_NO_MEMORY */
    size_t   arena_used;           /**< 输出：实际用量（**写回本结构体**，见上面的寿命要求）。
                                        解析完成后才有效；RETAIN_ALL 下实测 25493 B */
} jsdk_desc_config_t;

/**
 * 端点数据类型（对应 JSON 描述符的 type 字段）。
 * ⚠ 取值必须覆盖设备实际输出的全部 type。实测（v8，41029 字节）原始 JSON 中出现的
 *   type 及其次数：bool 88 / endpoint_ref 6 / float 247 / function 30 / int32 20 /
 *   int64 1 / json 1 / **object 66** / uint8 57 / uint16 18 / uint32 123 / uint64 3。
 *   其中 object 只出现在**无 id 的容器节点**上（因此不会成为端点，但解析器必须认识它）。
 * 解析器遇到未知 type 会**整体失败**（JSDK_ERR_PARSE），因为 type 决定了
 * PARAM_READ/WRITE 的字节长度与批量打包宽度，猜错会静默读错。
 */
typedef enum {
    JSDK_EP_U8 = 1, JSDK_EP_I8,
    JSDK_EP_U16,    JSDK_EP_I16,
    JSDK_EP_U32,    JSDK_EP_I32,
    JSDK_EP_U64,    JSDK_EP_I64,
    JSDK_EP_F32,    JSDK_EP_F64,
    JSDK_EP_BOOL,
    /* --- 以下为不可直接读写的“不透明”类型（仅用于枚举） --- */
    JSDK_EP_OBJECT,       /**< 容器对象（v8 共 66 个，均无 id） */
    JSDK_EP_ENDPOINT_REF, /**< 指向另一端点的引用（如 config.gpioN_pwm_mapping.endpoint） */
    JSDK_EP_JSON,         /**< 根节点占位（name="", id=0） */
    JSDK_EP_FUNCTION      /**< 方法（30 条，无 access 字段） */
} jsdk_ep_type_t;

/** 端点访问权限位。 */
#define JSDK_EP_ACCESS_R 0x01u
#define JSDK_EP_ACCESS_W 0x02u

/** 类型化值（jsdk_joint_param_get/set 使用）。 */
typedef struct {
    jsdk_ep_type_t type;
    union {
        uint8_t  u8;  int8_t  i8;
        uint16_t u16; int16_t i16;
        uint32_t u32; int32_t i32;
        uint64_t u64; int64_t i64;
        float    f32; double  f64;
        int      boolean;
    } v;
} jsdk_value_t;

/* ==========================================================================
 * 6. 上下文配置
 * ======================================================================== */

typedef struct {
    uint32_t magic;                 /**< 内部使用：ABI 魔数。必须置 0，由 SDK 填充。 */

    jsdk_can_hal_t hal;             /**< 必需。会在 init 时被复制。 */

    uint8_t  master_id;             /**< 主站源地址 1..254。**禁止 0**（设备将完全不回复）。 */
    uint8_t  is_fd;                 /**< 1 = CAN FD（默认，1M/5M BRS）；0 = Classic。*/
    uint8_t  is_fd_explicit;        /**< 1 = 调用者**明确**指定了 `is_fd`（CLI 的 `--classic` /
                                         `--data-bitrate`、Python 的 `is_fd=` 会置 1）。
                                         此时自动对齐**不会覆盖**它：与对端冲突只报告
                                         （`jsdk_context_framing_learned()` 返回 4）。
                                         0（默认）= `is_fd` 只是猜测，允许 SDK 在收到本
                                         关节第一帧时自动对齐到对端格式。

                                         ⚠⚠ **推荐组合**（两个 CLI 的自动模式）：
                                         `is_fd = 0; is_fd_explicit = 0;` —— 先按
                                         Classic 起步（FD 控制器也收经典帧，反之不成立），
                                         然后只收不发地泵 `jsdk_context_cycle_begin()`
                                         直到 `jsdk_context_framing_learned() != 0`，
                                         再决定是否改成 FD。理由：协议没有运行时协商，
                                         而“第一条帧就用错格式”不只是没人应 —— slcan 的
                                         FD 数据段速率是打开时配的，先按 FD 打开就回不
                                         去了（真机实测：之后改学也发不出去）。 */
    uint32_t period_ns;             /**< 期望控制周期（ns），用于 keepalive 与超时判定。0 = 自动。 */

    /** 等“状态序列跑完”的预算（ms）：`jsdk_joint_calibrate()` / `jsdk_joint_home()`
        这类“写 requested_state → 等它跑完”的阻塞命令。

        **0 = 用各自的内置默认**（标定 `JSDK_STATE_TIMEOUT_CALIBRATE_MS` = 120000，
        回零 `JSDK_STATE_TIMEOUT_HOME_MS` = 5000）；非 0 = 两个都用这个值。

        ⚠ 为什么标定默认是 **120 s**（原来是硬编码 20 s）：全标定要转**十几圈电气角**
          （`calib_scan_distance` 是电气弧度，本机 87.96 rad ÷ 2π = 14 圈；
          真机实测整条序列 >20 s）。旧值会在**序列还在跑**时就报“timeout”，
          把“没写进去”和“还没跑完”两件完全不同的事混成同一个提示。 */
    uint32_t state_timeout_ms;

    uint8_t  auto_keepalive;        /**< 1（默认）= cycle_end 内按需自动补喂狗帧。
                                         只对**设备侧开着**的协议超时（`break_timeout > 0`）
                                         生效；`0` = 设备侧已禁用超时 ⇒ 无狗可喂，
                                         此时不补帧（也不置风险位）。
                                         背景见 docs/DESIGN.zh-CN.md §6.3。 */
    uint8_t  clamp_target_position; /**< 目标越界策略（§6.10）：
                                         0（默认）= 拒绝并计数，本周期改发安全帧；
                                         1 = 静默钳位到量程后发送。 */
    uint8_t  enable_watchdog_hint;  /**< 1 = configure() 在**需要时**把设备 break_timeout
                                         写为 2×period：当前是 0（禁用）或现有超时
                                         比控制周期还短。设备本来设得很宽松时不动它。
                                         写完会**读回确认**；读不回来（真机 F28）只记
                                         一条 NOTE 并置 JSDK_JF_WATCHDOG_UNVERIFIED，
                                         不算致命错误。
                                         默认 0（不擅自修改客户设备配置）。 */
    uint8_t  max_joints;            /**< 关节容量；0 = JSDK_MAX_JOINTS_STATIC。 */
    uint8_t  rx_burst_limit;        /**< 单周期最多处理的接收帧数；0 = 默认 32。
                                         防止总线风暴阻塞控制循环。
                                         注：描述符下载走独立排空循环，不受此限。 */
    uint32_t state_poll_period_ms;  /**< 状态轮询的**每关节**周期（ms）；**0（默认）= 关闭**。
                                         与 `state_poll_per_cycle` 一起构成限速上限。
                                         见 jsdk_context_set_state_poll()。 */
    uint16_t state_poll_timeout_ms; /**< 状态轮询的在途超时（ms）；0 = 50。
                                         超时后本关节状态置为失效（不拿旧值充数）。 */
    uint8_t  state_poll_fields;     /**< 轮询哪些字段（`JSDK_STATE_*` 掩码）；0 = `STATE_ALL`。 */
    uint8_t  state_poll_per_cycle;  /**< 每个 `cycle_end()` 最多发出几个请求；0 = 1。`> 1` 时
                                         同一周期内的多个请求会让限速变松（不等应答就发下一个）——
                                         仅在多关节、且实测总线余量充足时才调大。 */

    /** 描述符获取与解析策略（必需，见 §5.5）。arena 必须由调用者提供。 */
    jsdk_desc_config_t desc;
} jsdk_context_config_t;

/** 填充默认值（hal 置零，master_id = 1，is_fd = 1，auto_keepalive = 1）。 */
JSDK_API void jsdk_context_config_default(jsdk_context_config_t *cfg);

/** `calibrate()` 的默认预算（ms）：全标定要转十几圈电气角，实测 >20 s。 */
#define JSDK_STATE_TIMEOUT_CALIBRATE_MS 120000u

/** `home()` 的默认预算（ms）：回零只是一段限速运动。 */
#define JSDK_STATE_TIMEOUT_HOME_MS        5000u

/* --------------------------------------------------------------------------
 * 6.2 关节配置
 * ------------------------------------------------------------------------ */

typedef struct {
    uint32_t magic;                 /**< 内部使用，置 0；由 SDK 填充。 */

    uint8_t  node_id;               /**< 1..254（ODrive: axis0.config.can.node_id；MIT: config.can_id）。 */
    uint8_t  axis;                  /**< 预留：多轴板轴号；当前固定 0。 */

    /* 以下为 0 时表示“从设备读取”。读取失败不会静默取默认值，
       而是置 unit_scale.valid = 0 并拒绝物理量 API。
       端点 ID 由运行时解析的 JSON 描述符提供（见 §18），无内置表；
       具体候选路径见 `jsdk_joint_get_device_family()` 与 docs/PROFILES.zh-CN.md。 */
    float gear_ratio;               /**< 齿比（ODrive: …gear_ratio；MIT: config.gr） */
    float mit_max_pos;              /**< 单位：rad（输出端）。
                                         ODrive: `axis0.controller.config.mit_max_pos`；
                                         MIT: `config.p_max` —— **0 = 软限位关闭**
                                         （固件出厂默认），此时位置位域按 ±12.5 rad
                                         编解码（SDK 自动兜底，见 `JSDK_JF_SCALE_FALLBACK`）。 */
    float mit_max_vel;              /**< 单位：rad/s（输出端；MIT: config.v_max，0 ⇒ 1.0） */
    float mit_max_torque;           /**< MIT **线上**力矩位域的满量程（输出端 N·m，**不是可达力矩**）。
                                         ODrive: `axis0.controller.config.mit_max_torque`（337）；
                                         MIT: `config.mit_tau_max`（读到 0 = 固件旧行为
                                         ⇒ 按 `current_lim × torque_constant × gear_ratio` 派生）。 */
    float mit_max_kp;               /**< ODrive: …mit_max_kp；MIT: config.kp_max */
    float mit_max_kd;               /**< ODrive: …mit_max_kd；MIT: config.kd_max */
    float torque_constant;          /**< N·m/A；解码 MIT 响应电流所必需（MIT: config.kt） */

    jsdk_mode_t initial_mode;       /**< jsdk_context_activate() 使用的模式 */
} jsdk_joint_config_t;

/**
 * 关键配置参数快照（供 CLI `dump-config` 与 Python `Context.dump_config()` 复用）。
 * 字段均为设备实际生效值（configure() 已读回并校验）。
 *
 * ⚠ 本快照需要**已标定**的关节：描述符下载完但没跑标定时，除 `node_id` 外的字段
 *   都填 0 而 `valid == 0`（`dump-config` 因此属于需要完整配置的命令）。
 */
typedef struct {
    float    gear_ratio;
    /* `mit_max_torque` = MIT 线上力矩位域满量程（输出端 N·m）：MIT 词汇即
       `config.mit_tau_max`（读到 0 时已按 i_max×kt×gr 派生）；
       `mit_max_pos` = 位置位域的**线上量程**：MIT 词汇 `config.p_max` 读到 0
       （软限位关闭）时按固件规则取 ±12.5 rad，见 `JSDK_JF_SCALE_FALLBACK`；
       ⚠ 它们都是**量程**，不是可达力矩/限位。字段顺序属于公共 ABI，不要重排。 */
    float    mit_max_pos, mit_max_vel, mit_max_torque, mit_max_kp, mit_max_kd;
    float    torque_constant;
    uint32_t node_id;
    uint32_t heartbeat_rate_ms;  /**< 设备侧心跳周期；**0 = 固件已关闭心跳**（不是"没读到"） */
    uint32_t break_timeout_ms;   /**< 设备侧协议级 CAN 超时；**0 = 已禁用超时检测**
                                      （最新固件语义；不再有 0→100 ms 的归一化）。
                                      ⚠ 真机实测该端点读回恒为 0（F28）——
                                      想确认“真的武装了”请看 JSDK_JF_WATCHDOG_UNVERIFIED。 */
    int      valid;
} jsdk_joint_config_snapshot_t;

/** 读取关键参数快照（配置阶段 API，可阻塞）。 */
JSDK_API jsdk_status_t jsdk_joint_read_config_snapshot(jsdk_joint_t *j,
                                              jsdk_joint_config_snapshot_t *out);

/* ==========================================================================
 * 7. 生命周期
 * ======================================================================== */

/**
 * 初始化上下文（零 malloc）。`ctx` 指向调用者提供的 jsdk_context_storage_t。
 * 失败时 ctx 处于未初始化状态，可直接丢弃。
 */
JSDK_API jsdk_status_t jsdk_context_init(jsdk_context_t *ctx, const jsdk_context_config_t *cfg);

/**
 * 添加关节。必须在 configure() 之前调用。
 * `jc->axis` 当前保留（固件 AXIS_COUNT = 1），置 0。
 */
JSDK_API jsdk_status_t jsdk_context_add_joint(jsdk_context_t *ctx,
                                     const jsdk_joint_config_t *jc,
                                     jsdk_joint_t **out_joint);

/**
 * 配置阶段（非实时上下文，允许阻塞式等待响应）：
 *   1. 握手：发一帧让设备学到本机 master_id（否则心跳发往 0x01）；
 *   2. **设备词汇解析**：按描述符里实际存在的端点名，把「语义」映射到端点 ID
 *      （见 `jsdk_joint_get_device_family()`）。目前支持两族：
 *        - ODrive 词汇：`axis0.motor.config.*` / `axis0.controller.config.mit_max_*`；
 *        - MIT 扁平词汇：`config.gr / config.kt / config.p_max / …`。
 *      缺 `mit_max_torque` 时用 `current_lim × torque_constant × gear_ratio` **派生**
 *      （三项必须是真读到的值，不猜）。MIT 词汇的 `config.mit_tau_max` 读到 **0**
 *      也走同一条派生路径（固件把它定义为 `I_MAX × KT × GR`）。
 *      ⚠ 这是**线上量程**，不是可达力矩；且 MIT **响应帧**的电流满量程是**另一个**
 *      值（`current_lim × gear_ratio`），不要用 `tau_max / torque_constant` 反推。
 *   3. 发现标定参数并读回实际值（`jsdk_joint_config_t` 里显式给的数值优先）；
 *   4. 端点解析：从设备下载 JSON 描述符（JSON_DESC_READ 0x24 → 0x25 流）并增量解析，
 *      得到全部端点 ID（见 §18）。**SDK 不内置静态端点表**，因此换固件不会读错参数。
 *      ⚠ 代价：实测描述符 41029 字节，FD 下 1+662 帧、Classic 1M 下 1+6839 帧；
 *      全量保留约 24.9 KB RAM。用 desc.retain / filter_paths 可降到 <1 KB。
 *      ⚠ 禁止在关节使能时执行（设备以 50 帧/ms 灌入，会挤掉控制帧触发看门狗）；
 *   5. 若 enable_watchdog_hint 且 period_ns 已知：在需要时设定协议超时
 *      （`break_timeout` / `can_timeout`；当前为 0 或比周期还短），并**读回确认**
 *      （读不回来只记 NOTE + 置 JSDK_JF_WATCHDOG_UNVERIFIED，不阻断配置）。
 *      ⚠ 端点宽度按描述符（ODrive u16 / MIT int32）；写死宽度会被固件静默拒绝。
 *      ⚠ 设备侧 `0` = **超时检测已禁用** ⇒ 不做“周期必须小于它”的校验
 *        （那个校验只在设备真的开着超时时有意义）。
 * 标定参数缺失/异常或两族词汇都不匹配 → `JSDK_ERR_NOT_FOUND` /
 * `JSDK_ERR_PROTOCOL`；后者还会让 `unit_scale.valid = 0`。
 *
 * @note 本函数**不要求**任何固定的 ODrive 路径；具体候选名见 `src/core/jsdk_profile.c`，
 *       解析结果可用 @ref jsdk_joint_get_device_family() 查询。
 */
JSDK_API jsdk_status_t jsdk_context_configure(jsdk_context_t *ctx);

/**
 * 按各关节 initial_mode 使能（等价于逐个调用 request_enable + 等待就绪）。
 *
 * **阻塞**：内部反复 `cycle_begin()` / `cycle_end()` 直到全部关节使能，
 * 因此**不能在 RT 控制回路里调用**（会使回路周期失控），也不能在它运行期间
 * 并发调用 cycle_*。
 *
 * 全有或全无的前置校验：任一关节没有有效标定 → 返回 `JSDK_ERR_BAD_STATE`，
 * 且**不改变任何状态**。
 *
 * ⚠ 超时（`JSDK_ACTIVATE_TIMEOUT_MS`）返回 `JSDK_ERR_TIMEOUT` 时，**设备状态是
 *   "部分已知"**：已经进入闭环的关节确实带电且由 SDK 驱动，卡住的那个没有。
 *   调用方**不能**当作"什么都没发生"：要么调 `jsdk_context_deactivate()` 收拾
 *   （它会逐个关节走安全关机并清掉所有排队请求），要么继续跑周期。直接退出进程
 *   的话，已使能的关节只能靠设备侧 break_timeout 兜底。
 *   超时消息里会报出**哪个**关节卡住、卡在哪一步、mode_state 是多少。
 */
JSDK_API jsdk_status_t jsdk_context_activate(jsdk_context_t *ctx);

/**
 * 安全关闭：hold_position() → 等待 2 周期 → STOP_MOTOR → 等待 IDLE。
 * 顺序不可颠倒，否则"停发控制帧"会直接触发看门狗故障。
 *
 * 本函数会**丢弃所有排队中的请求**（`enable_pending` / `disable_pending` /
 * `faultreset_pending`）后才逐个关节断电 —— 否则一个陈旧的使能请求会在返回后的
 * 下一个周期把电机重新使能，让"安全关闭"名不副实。
 * 返回后 `jsdk_joint_is_enabled()` 为 0、`tx_active` 为 0。
 */
JSDK_API void jsdk_context_deactivate(jsdk_context_t *ctx);

/** 释放内部状态（不做 deactivate；零 malloc 模式下不释放存储）。 */
JSDK_API void jsdk_context_destroy(jsdk_context_t *ctx);

/**
 * 堆模式便利构造（**独立可选文件** heap_optional.c，默认不编译）。
 * 需要在 CMake 打开 JSDK_ENABLE_HEAP。返回的上下文用 jsdk_context_free() 释放。
 */
JSDK_API jsdk_context_t *jsdk_context_create(const jsdk_context_config_t *cfg);
JSDK_API void            jsdk_context_free(jsdk_context_t *ctx);

/* ==========================================================================
 * 8. 循环边界（RT 安全：无阻塞、无 malloc、无日志）
 * ======================================================================== */

/**
 * 周期开始：接收并解码全部待处理帧，更新反馈与内部状态机。
 * @param app_time_ns 调用者的单调时间（ns）。用于新鲜度与超时判定。
 */
JSDK_API jsdk_status_t jsdk_context_cycle_begin(jsdk_context_t *ctx, uint64_t app_time_ns);

/**
 * 周期结束：编码并发送本周期指令、按需补喂看门狗、推进超时/故障状态。
 * 返回 JSDK_ERR_BAD_STATE 表示本周期检测到链路或配置性问题（细节见 last_error）。
 */
JSDK_API jsdk_status_t jsdk_context_cycle_end(jsdk_context_t *ctx);

/** 裸机 MCU 便利入口：等价于 cycle_begin() + cycle_end()。 */
JSDK_API jsdk_status_t jsdk_context_poll(jsdk_context_t *ctx, uint64_t app_time_ns);

/**
 * 对端 CAN 帧格式（Classic / FD）的**学习结果**。
 *
 * 协议**没有**运行时协商：设备用哪种格式由它自己的 `can.config.baud_rate` 决定，
 * 而 `jsdk_context_config_t.is_fd` 只是主站的**猜测**。猜错时发出去的帧设备
 * **根本不收**，现场只表现为“收得到心跳、但我的请求没人应”。
 *
 * 因此 SDK 在**第一次收到本关节发来的帧**时，会把发送格式对齐成对端的格式
 * （只学一次，且只认自己的 node_id），并通过本函数如实报告。
 *
 * ⚠ 若调用者**明确**指定了格式（`cfg.is_fd_explicit = 1`），自动对齐不会覆盖它 ——
 *   那属于“你写错了”，本函数返回 4 让你报出来（否则你会継续看着
 *   “心跳收得到、请求没人应”而无从下手）。
 *
 * @return 0 = 还没收到过本关节的帧（未学习）；
 *         1 = 已改为 **Classic**（配置是 FD，对端在发 Classic 帧）；
 *         2 = 已改为 **FD**（配置是 Classic，对端在发 FD 帧）；
 *         3 = 与配置一致，无需调整；
 *         4 = **你明确指定的格式与对端不一致**（帧格式未改动 —— 请改配置）
 *
 * @note 客户若显式知道对端格式（例如产线固定 1 Mbps Classic），
 *       应在 `cfg.is_fd` 里写对（并置 `is_fd_explicit`），把本函数返回的 1/2/4
 *       当成**配置提醒**打印出来。
 */
JSDK_API int jsdk_context_framing_learned(const jsdk_context_t *ctx);

/**
 * 会话预热的默认预算（ms）；`jsdk_context_warmup(ctx, 0)` 用这个值。 */
#define JSDK_WARMUP_TIMEOUT_MS 500u

/**
 * 会话预热**每轮**等响应的窗口（ms）。
 *
 * ⚠ 刻意取小：设备正常时一个往返只要几毫秒，而“首帧丢失”那种情况**等再久也没用**
 *（那条命令根本没进适配器）—— 该做的是**重发**，不是把窗口调大。窗口大只有一个
 *  效果：失败时更慢地告诉你。总预算见 `JSDK_WARMUP_TIMEOUT_MS`。
 * ⚠ 自写 HAL（尤其是 `now_ms()` 可能不前进的测试夹具）时注意：本函数另有
 ***轮次上限**（`预算/本值 + 2`），时钟冻住也不会卡死。
 */
#define JSDK_WARMUP_ATTEMPT_MS 50u

/**
 * **会话预热**：确认“主机 → 适配器 → 设备 → 回来”这一圈已经通了。
 *
 * @par 为什么需要它（真机现场，2026-09）
 *  slcan 这类 USB-CDC 适配器在主机打开端口（DTR/线控变化）后**会重置自己的输入缓冲**，
 *  于是我们发过去的**头一两条 ASCII 命令在它准备好之前就被丢掉**；而 Lawicel slcan
 *  **对帧行不回报结果**（本项目实测：`acks/nacks` 恒为 0）——主机**没有任何可观测信号**
 *  知道“这条命令没进去”。所以“等一会儿再发”（sleep）只能是概率性赌运气，
 *  唯一可验证的做法是：**用一个幂等请求去确认链路，没确认到就重发**。
 *
 * @par 做法
 *  发一个幂等的 `QUERY_DEVICE_INFO(0x46)`，然后等响应；
 *  每轮只等 `JSDK_WARMUP_ATTEMPT_MS`（50 ms，设备正常时一个往返只要几毫秒），
 *  没等到就重发，直到总预算用完。**丢几次都无所谓**——丢的帧发生在预热阶段，
 *  而预热本身就是“发→等→重发”的循环。因此**用户可见的第一条命令不再会莫名失败**。
 *
 *  成功时会顺便把 `tx_retries` 记上（“第 2 次尝试成功”在 `-v` 里看得到）。
 *
 *  ⚠ **预热的收发不参与帧格式学习**（`jsdk_context_framing_learned()`）：
 *    设备对 0x46 的回包可能**按请求的格式回**（经典 8 B / FD 16 B），
 *    所以在自动模式下会学到“与配置一致”——那只是**镜像**，而
 *    帧格式学习只认第一次结果，一旦锁死“一致”就**永远发现不了对端其实是
 *    FD**（自动对齐失效、显式配置冲突也报不出来）。
 *    对端真实格式仍然从**设备主动发出的帧**（心跳/告警）判断；
 *    两个 CLI 的做法是“先只听一耳朵（`cycle_begin()` 只收不发）→ 再预热”。
 *
 * @par 契约
 *  - **幂等且无副作用**：只读一个设备信息，可以在任何“会话开始”的时刻调用；
 *  - 同一个会话里成功后**再调是空操作**（已预热就直接返回 OK）；
 *  - **失败不致命**：返回 `JSDK_ERR_TIMEOUT` 只代表“设备没有应答”，
 *    调用方可以继续（只收不发的命令 —— `hb-dump` 这类 —— 仍然可用）；
 *    但**别把它当成功**：真机上设备掉电/线松了就是这一步最先暴露。
 *  - 需要至少一个关节（用它来确定 `node_id`），否则返回 `JSDK_ERR_BAD_STATE`。
 *
 * @note 推荐顺序（也是两个 CLI 的做法）：
 *       先按 **Classic** 起步（`is_fd = 0; is_fd_explicit = 0;`，FD 控制器也收经典帧）
 *       → `jsdk_context_warmup()` → 看 `jsdk_context_framing_learned()` 决定是否切 FD。
 */
JSDK_API jsdk_status_t jsdk_context_warmup(jsdk_context_t *ctx, uint32_t timeout_ms);

/* ==========================================================================
 * 9. 总线级操作
 * ======================================================================== */

/**
 * 节点发现。两级：
 *   1. 被动：静置 2 个心跳周期（默认 200 ms）收集 MsgType 0x48 的 Source 字段；
 *   2. 主动：对 1..max_probe 逐一发 QUERY_STATUS(0x40)，收响应。
 * @param ids       输出数组
 * @param cap       数组容量
 * @param found     输出实际数量
 * @param max_probe 主动探测的最大节点 ID（建议 16，0 = 仅被动）
 * 注意：不得在 activate() 之后、控制循环运行期间调用（会争用响应）。
 */
JSDK_API jsdk_status_t jsdk_context_discover(jsdk_context_t *ctx, uint8_t *ids, unsigned cap,
                                    unsigned *found, uint8_t max_probe);

typedef struct {
    uint32_t tx_frames;      /**< SDK 累计发送帧数 */
    uint32_t rx_frames;      /**< SDK 累计接收帧数 */
    uint32_t tx_failed;      /**< 发送失败次数 */
    uint32_t rx_dropped;     /**< 解析失败/未知消息丢弃数 */
    uint32_t keepalive_sent; /**< 自动补喂狗帧数 */
    uint32_t tx_retries;     /**< 因**无响应**而重发的次数（会话预热 + 幂等请求重发）。
                                  非 0 就说明这条链丢过帧——正常（slcan 首帧丢失是已知行为），
                                  但值得看一眼：它只花掉一个往返，语义不变。 */
    uint32_t tx_retries_req; /**< 上面那个总数里属于**幂等请求重发**的部分（运行中途丢帧）。
                                  预热那种“会话开头丢帧”是已知且无害的；**运行中途**
                                  还在持续丢帧则说明链路/适配器有问题，所以单独计数、
                                  便于区分（`err`/`info`/`read` 这类单发命令现在会
                                  自动重发一次 —— 见 `jsdk_ctx_request_retry()`）。 */
    uint32_t last_rx_age_ms; /**< 距最后一次成功接收的毫秒数 */
    uint32_t hal_bus_flags;  /**< HAL 自报链路状态（JSDK_HAL_BUS_*；无回调则 0） */
    uint32_t link_errors;    /**< HAL `recv()` 报错次数（总线抖动/掉线） */
    uint8_t  nodes_online;   /**< 在线节点数（按收到的 Source 统计） */
    uint8_t  link_up;        /**< 1 = 链路当前可用（曾成功收发且无未恢复的链路错误） */

    /* ---- 链路质量观测（v0.33 新增；都是“只读计数器”，不影响任何协议行为） ---- */
    uint32_t tx_retries_warm;  /**< 其中属于**会话预热**的部分（`jsdk_context_warmup()`）。
                                    会话开头丢帧是已知行为、重发即可，看到非 0 不必惊慌 */
    uint32_t req_timeouts;     /**< 请求**等待超时**的次数（含后来被重发救回的）。
                                    判“链路到底稳不稳”看这个：
                                    `req_timeouts` 持续增长而 `tx_retries_req` 不增长 =
                                    重发也救不回（设备/线缆问题）；两个一起长 = 偶发丢帧 */
    uint8_t  last_retry_what;  /**< 最近一次自动重发的类别：0 从未 / 1 会话预热 / 2 幂等请求 */
    uint8_t  _reserved[3];     /**< 对齐占位（保持字段偏移稳定，不要写） */
    uint32_t last_retry_age_ms;/**< 距最近一次自动重发的毫秒数（`last_retry_what == 0` 时无意义） */

    /* ---- 状态轮询观测（v0.37 新增；`jsdk_context_set_state_poll()` 关闭时恒为 0） ---- */
    uint32_t state_sent;       /**< 已发出的状态请求帧数。
                                    ⚠ `fields = POS_VEL|CURRENT` 时一次轮询 = **2 帧**，
                                    所以这个数是帧数而不是“轮询次数” */
    uint32_t state_ok;         /**< 其中**拿到应答**的次数（在途请求在超时前收到了对应的 0x41/0x44） */
    uint32_t state_timeout;    /**< 在途请求**超时**的次数（设备没答）。
                                    判“轮询到底有没有用”看这四个的比值：
                                    `state_ok / state_sent` 低 ⇒ 总线被控制帧挤满或链路丢帧 */
} jsdk_bus_state_t;

/**
 * 读总线/链路统计快照（不产生总线交互；**MCU 侧建议周期调用做健康告警**）。
 *
 * @note 字段里“归零/回填”的差异：`nodes_online`、`last_rx_age_ms`、`last_retry_age_ms`
 *       是按**当前时刻**现算的，其余是累计计数器。
 * @note 判“链路稳不稳”看 `req_timeouts`（等超时的次数，含被重发救回的）与
 *       `tx_retries{,_warm,_req}`（按类别拆分）；`last_retry_what` 说最近一次重发是哪类。
 */
JSDK_API jsdk_status_t jsdk_context_get_bus_state(jsdk_context_t *ctx, jsdk_bus_state_t *state);

/** 最近一次错误的可读文本（含关节/给定量/量程，可直接读给工程师）。 */
JSDK_API const char *jsdk_context_last_error(jsdk_context_t *ctx);

/** 广播 ESTOP（MsgType 0xC0，最高仲裁优先级）。载荷被固件忽略，无响应。 */
JSDK_API void jsdk_context_estop(jsdk_context_t *ctx);

/* ==========================================================================
 * 10. 关节反馈
 * ------------------------------------------------------------------------
 * 关节配置结构体 jsdk_joint_config_t 定义在 §6.2。
 * ======================================================================== */

typedef struct {
    double   pos;            /**< 输出端 rad */
    double   vel;            /**< 输出端 rad/s */
    double   current_A;      /**< 电机端 A（由 MIT 响应解码；满量程见 docs/DESIGN §2.2：
                                  MIT 词汇是 `current_lim × gear_ratio`，ODrive 词汇是
                                  `min(mit_max_torque / torque_constant, 80 A)`） */
    double   torque_Nm;      /**< 估算值：current_A × torque_constant × gear_ratio */
    double   t_motor_C;      /**< 电机温度（心跳，1 °C） */
    double   t_fet_C;        /**< MOSFET 温度（心跳，1 °C） */
    double   vbus_V;         /**< 母线电压（心跳） */
    double   ibus_A;         /**< 母线电流（心跳） */

    jsdk_axis_state_t axis_state;   /**< 归一化状态 */
    jsdk_mode_t       mode;         /**< 当前模式 */
    jsdk_modestate_t  mode_state;   /**< 固件原始 nibble */

    uint8_t  err_code;       /**< MIT 响应 4-bit ErrorCode（0 = NONE） */
    uint8_t  hb_error;       /**< 心跳 5-bit 子系统错误位图 */
    uint32_t axis_error;     /**< 可选：QUERY_ERROR(0x45) type=5 的 32-bit */

    uint32_t age_ms;         /**< 距上次有效反馈 */
    uint32_t tx_rejected;    /**< 累计被拒绝的越界指令数 */
    uint32_t tx_frames;      /**< 累计发出的控制帧数 */
    uint16_t status_flags;   /**< JSDK_JF_* 粘滞标志 */

    int      online;         /**< 曾经收到过有效帧 */
    int      valid;          /**< 本次数据来自新的有效帧 */
} jsdk_joint_feedback_t;

/**
 * 读**缓存**的关节反馈（不产生总线交互）。
 *
 * @note `age_ms` 是距最近一次有效反馈的毫秒数：**先看它再看数据** ——
 *       陈旧数据上的 `pos/vel` 不能当“当前状态”用（`JSDK_JF_STALE` 会置位）。
 */
JSDK_API jsdk_status_t jsdk_joint_get_feedback(const jsdk_joint_t *j, jsdk_joint_feedback_t *fb);

/**
 * 反馈新鲜度阈值（ms）—— 与 `feedback().age_ms` 直接可比：`age_ms > 阈值` 就会置
 * `JSDK_JF_FEEDBACK_STALE`。
 *
 * @par 为什么公开它
 *   阈值原先只能由 SDK 内部推算，客户看到 `JSDK_JF_FEEDBACK_STALE` 时无法判断
 *   “差了多少”。公开之后一行就能判：`fb.age_ms > jsdk_joint_get_stale_ms(j)`。
 *
 * @par 取值
 *   下列各项取**最大值**（越大越保守，避免误报 stale）：
 *     1. `heartbeat_rate_ms × 3`（心跳是唯一无需请求的周期反馈）；
 *     2. 控制周期 × 6；
 *     3. **状态轮询周期 × 4**（v0.37：反馈源改成“按需轮询”后必须计入，
 *        否则轮询比心跳慢时会看到“数据明明刚回来、却一直 stale”）；
 *     4. 硬下限 50 ms。
 * @note 无副作用（`const`），可在 RT 路径调用；`j` 非法时返回硬下限 50。
 */
JSDK_API uint32_t jsdk_joint_get_stale_ms(const jsdk_joint_t *j);

/**
 * 配置 **SDK 侧限速状态轮询**（`QUERY_POS_VEL 0x41` / `QUERY_CURRENT 0x44`）。
 *
 * @par 与 jsdk_joint_request_state() 的关系
 *   后者是“我自己决定什么时候发”的**原语**；本函数是“SDK 按周期替我发”的**调度器**，
 *   内部就是用那个原语发帧，因此：
 *     - **每总线最多一个在途请求**（等应答或超时后才发下一个）⇒ 不会自己把总线压满；
 *     - 按 `node_id` **升序轮转**（确定性，便于复现;多关节不会“饿死”某个关节）；
 *     - 每个 `cycle_end()` 最多发 `per_cycle` 个（默认 1）⇒ 每 tick 预算可控；
 *     - 应答走 `cycle_begin()` 里**已有的**收帧路径回填 `feedback()`，不新增缓存。
 *
 * @param ctx       上下文
 * @param period_ms **每关节**的轮询周期（ms）；`0` = **关闭**（默认，行为与本函数不存在时一致）。
 *                  真机参考值 **100 ms（10 Hz）**：一次轮询在 Classic 上 ≈ 2 帧、
 *                  实测（`tools/state_poll_probe.py`）每周期墙钟中位 58 µs。
 * @param per_cycle 每个 `cycle_end()` 最多发几个请求；`0` = 1。
 * @param fields    轮询字段（`JSDK_STATE_POS_VEL` / `JSDK_STATE_CURRENT` 的按位或）；
 *                  `0` = 两个都轮询。含未知位 → `JSDK_ERR_INVALID_ARG`。
 * @param timeout_ms 在途超时；`0` = 50 ms。超时后该关节状态**失效**
 *                  （计数 `state_timeout`，**不拿旧值冒充当前值**）。
 *
 * @return `JSDK_OK`；`JSDK_ERR_INVALID_ARG`（`ctx` 非法 / `fields` 含未知位）。
 *
 * @par 总线负载算式（设计时用）
 *   `帧率 ≈ 关节数 × fields的帧数 / (period_ms/1000)`；例如 7 关节、
 *   只轮询 `POS_VEL`、`period_ms = 100` ⇒ 70 帧/s（1 Mbps 下 ≈ 7% 负载，
 *   加上控制帧仍有充足余量）。**`STATE_ALL` 会让帧数翻倍**。
 *
 * @warning 轮询帧**不喂设备看门狗** ⇒ 它只能**额外**发，不能顶替控制帧。
 * @warning `period_ms` **不**是“每 tick 发一次”的开关：它必须明显大于一个往返
 *          （真机 ≈ 2 ms），否则在途请求会一直占着槽位。
 * @note 可在 `configure()` 前调用（0x41 不依赖描述符）；运行中改参数立即生效，
 *       传 `period_ms = 0` 即关闭（在途请求会被放弃并计入 `state_timeout`）。
 */
JSDK_API jsdk_status_t jsdk_context_set_state_poll(jsdk_context_t *ctx, uint32_t period_ms,
                                                   uint8_t per_cycle, uint8_t fields,
                                                   uint16_t timeout_ms);

/* ---- 非阻塞状态请求：驱动中的新鲜反馈（不与 tick 互斥） ---- */

/** `jsdk_joint_request_state()`：请求位置/速度（`QUERY_POS_VEL` 0x41）。 */
#define JSDK_STATE_POS_VEL  0x01u
/** `jsdk_joint_request_state()`：请求电流（`QUERY_CURRENT` 0x44）→ 电流与**估计**力矩。 */
#define JSDK_STATE_CURRENT  0x02u

/**
 * 请求一次状态读取（`QUERY_POS_VEL` 0x41 / `QUERY_CURRENT` 0x44）—— **发出即返回，不等应答**。
 *
 * @par 为什么需要它
 *   某些固件上设备主动上报的帧**不会更新**（`fb.pos/vel` 恒 0 且
 *   `JSDK_JF_FEEDBACK_STALE` 置位），而其它所有读路径
 *   （`jsdk_joint_param_get*()` / SDO / 批量读）都要**在调用者线程里等应答**：
 *   真机单次 1.4〜5.5 ms，而 1 kHz 的 tick 只有 1 ms ⇒ 在 RT 循环里用不了。
 *   本函数只把**请求帧**交给 HAL；应答由 `jsdk_context_cycle_begin()` 的收帧
 *   路径解码并回填到 `jsdk_joint_feedback_t`（`pos`/`vel` 来自 0x41；
 *   `current_A`/`torque_Nm` 来自 0x44）—— 于是“读”不再与 tick 互斥。
 *
 * @param fields `JSDK_STATE_POS_VEL` / `JSDK_STATE_CURRENT` 的按位或
 *               （`0` 或含未知位 → `JSDK_ERR_INVALID_ARG`）。两个都给 = **两帧**。
 *
 * @return `JSDK_OK` = 请求帧**已交给 HAL**（⚠ 不代表设备收到，更不代表会有应答）；
 *         `JSDK_ERR_INVALID_ARG`（`j` 非法 / `fields` 为 0 或含未知位）；
 *         `JSDK_ERR_TRANSPORT`（HAL 发送失败）。
 *
 * @par 时序（推荐用法）
 *   @code
 *   jsdk_context_cycle_end(ctx);                      // 本 tick 的控制帧已发完
 *   jsdk_joint_request_state(j, JSDK_STATE_POS_VEL);  // 在 tick 间隙发请求
 *   ... 下一次循环开始时，应答已经躺在缓存里 ...
 *   jsdk_context_cycle_begin(ctx, now_ns);            // 收帧 → 回填 fb
 *   jsdk_joint_get_feedback(j, &fb);                  // 先看 fb.age_ms
 *   @endcode
 *   典型延迟 1〜2 个 tick（请求 → 应答 → 下一次 `cycle_begin()` 收帧）。
 *
 * @par 判据永远是 `age_ms`（**不要在这里等**）
 *   本函数不重发、不排队、不保证有应答：丢了就是丢了。用
 *   `jsdk_joint_get_feedback().age_ms` 与 `JSDK_JF_FEEDBACK_STALE` 判定可信度；
 *   需要更稳的节奏就自己按 `age_ms` 重发。
 *
 * @warning **0x41/0x44 不喂设备看门狗**（见 `jsdk_msgtype_feeds_watchdog()` 的说明）
 *          ⇒ 这类请求帧只能**额外**发，**不能顶替控制帧**，否则设备会按
 *          `break_timeout` 停下来。
 * @warning 本函数走 **raw 发送**（不触发会话预热）：RT 路径不能被预热（最长数百 ms）
 *          拖住。会话开头的丢帧请在初始化里用 @ref jsdk_context_warmup() 解决。
 * @note 限速：真机建议 **≤10 Hz/关节**（一次轮询 ≈ 2 帧的总线时间；本函数自己不拦）。
 * @note 不产生任何阻塞读、不改变 `cycle_*()` 的行为；`configure()` 前后都可调用
 *       （0x41 是协议原始查询，不依赖描述符）。
 */
JSDK_API jsdk_status_t jsdk_joint_request_state(jsdk_joint_t *j, uint32_t fields);

/** 是否已使能（使能序列走完才算 `1`；只发控制帧但没走完序列时为 `0`）。不产生总线交互。 */
JSDK_API int jsdk_joint_is_enabled(const jsdk_joint_t *j);
/** 是否有故障（MIT 4-bit 错误码 / 心跳位 / 0x45 明细的**并集**）。不产生总线交互。 */
JSDK_API int jsdk_joint_is_fault  (const jsdk_joint_t *j);

/** 固件原始 ModeState nibble（不经归一化），用于排障。 */
JSDK_API jsdk_modestate_t jsdk_joint_get_mode_state(const jsdk_joint_t *j);

/**
 * 固件 `axis0.current_state`（AxisState 0..16）—— **与上面的 ModeState nibble
 * 不是同一个枚举**。回报值 3 = 标定中、11 = 回零中。
 *
 * @par 数据来源（v0.40 起）
 *   `configure()` 时读一次端点；此后**由心跳持续刷新** —— 心跳 byte\[1\] 的高
 *   4 bit 就是固件 `axis.current_state_`（固件用 `(state << 4) | control_mode`
 *   打包），所以不需要额外请求就能跟上设备真实状态。
 *
 *   ⚠ 旧实现（≤ v0.39）只在 `configure()` 读一次就再也不更新：真机实测
 *   `activate()` 后关节已在闭环（心跳 state=8），本函数却仍返回 **1（IDLE）**，
 *   与 `is_enabled()` / `get_mode_state()` 互相矛盾 —— 按它判断"是否已使能"
 *   会得到错误结论。现已修复（回归见 `tests/test_joint.c` 的
 *   `can_state follows heartbeat`）。
 *
 * @note 心跳只有 4 bit，**大于 15 的 AxisState 无法表达**（固件对此会静默截断成
 *       0，见 `cb_heartbeat.h` 问题 1）；需要精确子状态（如 16）时用
 *       `jsdk_joint_request_state()` 之外的端点读路径。
 * @return 状态值；尚未读到过返回 -1。用 `jsdk_can_axis_state_name()` 取名字。
 */
JSDK_API int jsdk_joint_get_can_state(const jsdk_joint_t *j);

/**
 * 本关节**实际解析到**的设备词汇家族（`jsdk_devfamily_t`）。
 *
 * @note 解析依据是运行时下载的 JSON 描述符里**实际存在的端点名**，不是固件版本号 ——
 *       所以同一份 SDK 可以同时接 ODrive 词汇的关节和扁平端点名的关节。
 * @note 描述符已在手但还没跑 `configure()` 时，本函数会**只读探测**一次（不改关节
 *       状态）：`err` 这类纯诊断命令要靠它把 `0x45` 的原始位图按正确的表解释。
 *       描述符都还没有时返回 `JSDK_DEVFAMILY_AUTO`（此时**不要**猜位图语义）。
 */
JSDK_API int jsdk_joint_get_device_family(const jsdk_joint_t *j);

/**
 * 强制指定设备词汇家族（默认 `JSDK_DEVFAMILY_AUTO` = 按描述符自动识别）。
 *
 * 用途：
 *  - 总线上同时存在多套词汇、自动识别的优先顺序不适用时；
 *  - 测试 / 未来新增厂商（例如 moteus）时显式选路。
 *
 * ⚠ 必须在 `jsdk_context_configure()` **之前**调用。传入未知值按 `AUTO` 处理
 *   （不报错，便于旧二进制把未初始化的填充字节传进来时仍能工作）。
 *
 * @return `JSDK_OK`；已 `configure()` 或句柄无效时返回 `JSDK_ERR_BAD_STATE` /
 *         `JSDK_ERR_INVALID_ARG`。
 */
JSDK_API jsdk_status_t jsdk_joint_set_device_family(jsdk_joint_t *j, int family);

/** 清除粘滞状态标志位。 */
JSDK_API void jsdk_joint_clear_status_flags(jsdk_joint_t *j, uint16_t mask);

/* ==========================================================================
 * 11. 控制（单位：输出端 rad / rad/s / N·m）
 * ------------------------------------------------------------------------
 * 本组函数均为 void 且 RT 安全（无分支、无日志、不返回错误）。
 * 越界与非法值在 cycle_end() 编码阶段按 §6.10 策略处理。
 * ======================================================================== */

/* --- 使能与模式 ---
 *
 * ⚠⚠ `request_enable()` / `request_disable()` **都是非阻塞请求**，真正的状态变化
 *     发生在后续若干次 `cycle_end()` 里（见下）。**它们返回后设备并没有立刻动作**，
 *     这是本 API 最容易踩的地方：
 *
 *       - `request_enable()` 之后 `is_enabled()` 仍为 0，直到整条序列走完 ——
 *         期间**绝不允许**把电机当成"已使能"去下发运动指令；
 *       - `request_disable()` 之后 `is_enabled()` 仍可能为 1（实测仿真后端需 5 个
 *         控制周期才落地），也就是"我调了 disable()，电机还带着劲"。
 *         要"确认已断电再返回"，用 `jsdk_context_deactivate()`（阻塞，幂等）。
 *
 * 需要"请求并等到就绪"的语义，用 `jsdk_context_activate()` / `jsdk_context_deactivate()`。
 *
 * ## 使能序列（request_enable）
 * 1. `CLEAR_ERRORS` → 2. `START_MOTOR` → 3. 轮询直到 mode_state 进入闭环
 * → 4. 发**安全首帧**并置 `tx_active`。
 * 第 4 步是硬性安全要求：首帧的 pos 取**当前反馈位置**（若客户没设过目标）、
 * vel/tau 取 0、kp/kd 取 0 —— 因此"使能瞬间"电机既不跳向残留目标也不输出力矩，
 * 而是**原地保持**。见 §6.4。
 *
 * ## 失能序列（request_disable）
 * 1. 发一帧安全目标（先发再停，避免"停发即看门狗故障"）
 * → 2. **等 2 个控制周期** → 3. `STOP_MOTOR`
 * → 4. 轮询直到 mode_state 为 IDLE/RESET，然后清 `tx_active`。
 * 第 1、2 步不可省：直接 `STOP_MOTOR` 或干脆停发帧，设备会在 break_timeout 后
 * 报看门狗故障，现场表现为"正常关机却留下一个故障码"。
 */
JSDK_API void jsdk_joint_request_enable     (jsdk_joint_t *j, jsdk_mode_t mode);
JSDK_API void jsdk_joint_request_disable    (jsdk_joint_t *j);
JSDK_API void jsdk_joint_request_fault_reset(jsdk_joint_t *j);
JSDK_API void jsdk_joint_set_mode           (jsdk_joint_t *j, jsdk_mode_t mode);

/**
 * **阻塞式**清故障：推进状态机直到故障消失，必要时回退到"直接写锁存错误位"。
 *
 * 为什么不能只靠 @ref jsdk_joint_request_fault_reset（真机实测，ODrive）：
 *  1. 那个状态机只发 `STOP_MOTOR` + `CLEAR_ERRORS(0x65)`，而 **`0x65` 清不掉
 *     某些位**（实测 `axis0.error` 的 `ERROR_CAN_BUS_FAILED`）；能清掉它的是
 *     **写 `axis0.error = 0`**（描述符里它是可写端点）。
 *  2. 更隐蔽：`feedback().axis_error` 是 **`0x45` 查询的快照**，之后不会自己刷新
 *     ⇒ 同一进程里只要查过一次错误明细，`is_fault()` 就永远为真，
 *     "清不掉"其实是"缓存没更新"。
 * 所以本函数在推进状态机之后还会：**写 `axis0.error = 0`**（若该设备提供该端点），
 * 然后**重新取一次 `0x45`** 刷新缓存，再判定。
 *
 * @param timeout_ms 等状态机清完的预算（0 = 默认 2000 ms）。来自**时钟**，
 *                   不是迭代次数。
 * @return `JSDK_OK` = 已确认清掉；`JSDK_ERR_PROTOCOL` = 设备仍有故障
 *         （原因还在，重试无用，看 `last_error` 的分项）；`JSDK_ERR_TRANSPORT`
 *         = 链路问题。
 *
 * @note 不动电机（只有 `STOP_MOTOR`）；不写 Flash。
 */
JSDK_API jsdk_status_t jsdk_joint_fault_reset_wait(jsdk_joint_t *j,
                                                   uint32_t timeout_ms);

/* --- 物理量入口（推荐） --- */
JSDK_API void jsdk_joint_set_target_position_rad  (jsdk_joint_t *j, double rad);
JSDK_API void jsdk_joint_set_target_velocity_rad_s(jsdk_joint_t *j, double rad_s);
JSDK_API void jsdk_joint_set_target_torque_Nm     (jsdk_joint_t *j, double Nm);

/* --- MIT 力位混合 --- */

/**
 * 发送 MIT 指令。**kp/kd 为线上值，原样透传**（与 cyberbeast_tool.py 一致）。
 *
 * @note kp/kd 的**输出端等效刚度就是 kp 本身**（不被 gear_ratio 缩放）。
 *       真机实测（2026-09-29，固件 v4.2.55_fw-v0.6.10）三组独立测量得
 *       K_out/kp = 1.019 / 1.000 / 1.008。
 *       （历史：本注释曾写 `kp × gear_ratio / (2π)`，后又写 `kp / gear_ratio`，
 *         均已被实测推翻。详见 src/core/jsdk_units.c 的推导说明。）
 */
JSDK_API void jsdk_joint_set_mit(jsdk_joint_t *j,
                        double pos_rad, double vel_rad_s,
                        double kp, double kd, double tau_Nm);

/** 以**输出端真实刚度/阻尼**为输入；与 kp/kd 数值相同（SDK 不做齿比换算）。 */
JSDK_API void jsdk_joint_set_mit_stiffness(jsdk_joint_t *j,
                                  double pos_rad, double vel_rad_s,
                                  double stiffness_Nm_per_rad,
                                  double damping_Nm_per_rad_s,
                                  double tau_Nm);

/* --- 协议原始量入口（逃生通道） ---
 *
 * 语义 = **各模式的协议原始量**，SDK 不做任何换算。逐模式定义：
 *   MIT      : 不适用（请用 set_mit）
 *   CSP/POS  : raw / 1000 = 目标位置，单位【度】（输出端）
 *   CSV/VEL  : raw / 1000 = 目标速度，单位【RPM】（输出端）
 *   CST      : raw / 1000 = 目标力矩，单位【N·m】（输出端）
 *   CURRENT  : raw / 1000 = 目标电流，单位【A】（电机端）
 * SDK 将 raw 按 /1000 定点化后按模式编码；Classic 模式下 POS 的
 * vel_lim/cur_lim 为 i16 定点，超出部分按 §6.10 处理。
 */
JSDK_API void jsdk_joint_set_target_position(jsdk_joint_t *j, int32_t raw);
JSDK_API void jsdk_joint_set_target_velocity(jsdk_joint_t *j, int32_t raw);
JSDK_API void jsdk_joint_set_target_torque  (jsdk_joint_t *j, int16_t raw);

/* --- 限制量（CSP/POS、CSV/VEL、CURRENT 模式） --- */

/**
 * POS/VEL 模式的**力矩上限**（推荐，语义与量纲都不含糊）。
 *
 * @param vel_lim_rad_s  限速（**输出端** rad/s）。
 * @param tau_lim_Nm     力矩上限（**电机端** N·m）—— 见下方“两个上限的区别”。
 *
 * @par 它写的是哪个参数？
 *   CSP/CSV 帧的第 5..8 字节在线上是 **电机端 A**，但固件
 *   `cmd_pos_control()` / `cmd_vel_control()` 的用法是：
 *   @code
 *   axis.motor_.config_.torque_lim = cur_limit_a * axis.motor_.config_.torque_constant;
 *   @endcode
 *   即它设的是 **`torque_lim`（正常工作力矩上限）**。
 *   本 API 就按这个真实语义给入口：传 N·m，SDK 内部除以 `torque_constant`
 *   换成线上 A，客户不必自己算电流。
 *
 * @par ⚠ 两个“上限”不是一回事（真机核实）
 *   | 参数 | 作用 | 越界后果 |
 *   |---|---|---|
 *   | `motor.config.current_lim` | **过流告警门限**：`Itrip = current_lim + current_lim_margin` | **`disarm_with_error(ERROR_CURRENT_LIMIT_VIOLATION)`** |
 *   | `motor.config.torque_lim`  | **正常工作力矩上限**：`max_torque = clamp(电流限值×力矩常数, 0, torque_lim)` | 静默钳位，**不报错** |
 *
 *   固件在 CSP/CSV 里**刻意不动** `current_lim`（源码注释：“不修改 current_lim
 *   避免误触发告警”）。故本 API **不会**改变告警门限；客户的 `current_lim`
 *   本来就应该大于 `torque_lim / torque_constant`。
 *
 * @par ⚠ 不发这个值会怎样（真机实测的静默陷阱）
 *   不调用 ⇒ `tau_lim_Nm` 保持 0 ⇒ 每帧都往固件写 `torque_lim = 0` ⇒
 *   电流环被钳到 0 ⇒ **电机不出力，但 `is_enabled()` 仍为 1、无 fault、
 *   `tx_rejected == 0`**，现场就是“使能成功却完全不转”。
 *   为避免这个坑，`configure()` 会用设备读回的
 *   `axis0.motor.config.current_lim × torque_constant` 作为**默认上限**，
 *   所以不调也能正常工作；只有连 `current_lim` 都读不到时才置
 *   `JSDK_JF_TORQUE_LIM_UNSET` 并用保守值兜底。
 *
 * @note 负值/NaN 视为“未设置”（走默认值）。CSP/CSV 会**每帧**重写设备的
 *       `torque_lim`，所以中途改本值在下一控制周期即生效。
 */
JSDK_API void jsdk_joint_set_torque_limit_Nm(jsdk_joint_t *j, double vel_lim_rad_s,
                                             double tau_lim_Nm);

/**
 * @deprecated 请改用 @ref jsdk_joint_set_torque_limit_Nm()。
 *
 * 语义与上面**完全相同**，只是参数按**线上单位（电机端 A）**给：
 * `tau_lim_Nm = cur_lim_A × torque_constant`。
 *
 * 旧名字 `cur_lim_A` 容易被误读成“改 `current_lim`（告警门限）”，
 * 实际改的是 `torque_lim`（力矩上限）—— 保留本函数只为兼容既有代码。
 */
JSDK_API void jsdk_joint_set_limits   (jsdk_joint_t *j, double vel_lim_rad_s, double cur_lim_A);

/**
 * CURRENT 模式的目标电流（**电机端** A）。
 *
 * @warning **不喂看门狗** —— 与固件一致：`0x04` 不刷新 `last_cmd_time_`。
 *          只发电流指令时设备的协议级超时保护**永远不会武装**。
 */
JSDK_API void jsdk_joint_set_current_A(jsdk_joint_t *j, double amp);

/* --- 安全动作 --- */

/**
 * 按当前模式发送**最小能量**指令（默认"自由"，不主动抱持）：
 *   MIT            : pos = 实际位置, vel = 0, kp = kd = 0, tau = 0  → 电机泄力
 *   CSP/POS        : target = 实际位置，保留上次 vel_lim / cur_lim
 *   CSV/VEL        : target = 0
 *   CST/CURRENT    : 0
 * 无效（不发送）：若实际位置尚未获得（online == 0），本周期退回 keepalive 语义。
 */
JSDK_API void jsdk_joint_hold_position(jsdk_joint_t *j);

/** 主动抱持（PD 锁位）。kp/kd 为线上值，量纲同 jsdk_joint_set_mit()。 */
JSDK_API void jsdk_joint_hold_position_pd(jsdk_joint_t *j, double kp, double kd);

/* ==========================================================================
 * 12. 系统管理 / 运维（配置阶段 API，可阻塞等待响应）
 * ======================================================================== */

/** SET_ZERO(0x61)：把当前位置设为零点。不落 Flash。 */
JSDK_API jsdk_status_t jsdk_joint_set_zero_here(jsdk_joint_t *j);

/** 标定：向 axis0.requested_state 写 3（FULL_CALIBRATION_SEQUENCE），等待状态跳转。
 *  期间禁止发送控制帧。耗时可能数秒。 */
JSDK_API jsdk_status_t jsdk_joint_calibrate(jsdk_joint_t *j);

/** 回零：向 axis0.requested_state 写 11（AXIS_STATE_HOMING）。 */
JSDK_API jsdk_status_t jsdk_joint_home(jsdk_joint_t *j);

/** CONFIG_SAVE(0x22)：把当前配置写入 Flash（无响应，SDK 等待并读回校验）。 */
JSDK_API jsdk_status_t jsdk_joint_save_config(jsdk_joint_t *j);

/** RESET_DEVICE(0x64)：软复位。之后需重新握手。 */
JSDK_API jsdk_status_t jsdk_joint_reset_device(jsdk_joint_t *j);

/**
 * SET_NODE_ID(0x60)。注意：协议不落 Flash；persist=1 时 SDK 追加 CONFIG_SAVE，
 * 并在成功后更新本关节的 node_id。
 */
JSDK_API jsdk_status_t jsdk_joint_set_node_id(jsdk_joint_t *j, uint8_t new_id, int persist);

/**
 * 设置设备看门狗超时（写端点 73 = `can.config.break_timeout`，单位 ms）。
 *
 * **`ms == 0` = 关闭设备侧的协议级 CAN 超时检测**（最新固件 `auto_stop_if_timeout()`
 *   首句 `if (timeout_ms == 0) return;`，且配置项默认值就是 0）。
 *   早期固件把 0 当成 100 ms 且无法关闭，所以旧文档写的“0 ≠ 关闭”**已经过时**。
 *   `ms > 0` 时才真正开启；且这个保护**只在该设备收到过控制类帧（`is_ctrl`）后才武装**
 *   —— 纯 `CURRENT_CONTROL(0x04)` 的客户端永远武装不了（FIRMWARE_ISSUES F19）。
 *
 * @warning 写入不落 Flash；需要持久化请再调 `jsdk_joint_save_config()`。
 * @warning 真机（fw 1545）实测：**该端点的读回恒为 0**，写 250 立刻读也是 0。
 *          SDK 因此按“写入值”保守处理（继续喂狗是安全方向），但会置
 *          `JSDK_JF_WATCHDOG_UNVERIFIED` 并在 `last_error` 里说明“未能校验”。
 *          详见 `FIRMWARE_ISSUES.zh-CN.md` F28。
 */
JSDK_API jsdk_status_t jsdk_joint_set_watchdog_ms(jsdk_joint_t *j, uint32_t ms);

typedef struct {
    uint32_t hw_version;   /**< QUERY_DEVICE_INFO(0x46) */
    uint32_t fw_version;
    uint64_t serial;       /**< 仅 CAN FD 返回；Classic 为 0 */
    uint8_t  classic;      /**< 1 = 设备工作在 Classic 模式 */
} jsdk_device_info_t;

/**
 * 读设备信息（`QUERY_DEVICE_INFO` 0x46：hw/fw 版本 + 序列号；配置阶段 API，阻塞）。
 *
 * @note ⚠ **Classic 下响应只有 8 字节**（hw + fw），因此 `serial` 恒为 0 —— 那是协议
 *       如此，不是设备没序列号（FD 下是 16 字节、含序列号）。
 */
JSDK_API jsdk_status_t jsdk_joint_get_device_info(jsdk_joint_t *j, jsdk_device_info_t *info);

/* ==========================================================================
 * 13. 故障诊断
 * ======================================================================== */

typedef struct {
    int      valid;
    uint8_t  mit_err;      /**< MIT 响应 4-bit ErrorCode */
    uint8_t  hb_flags;     /**< 心跳 5-bit 子系统位图 */
    /* 以下来自 QUERY_ERROR(0x45)，0 表示未查询或该子系统无错误 */
    uint32_t motor_error;      /**< type 0 */
    uint32_t encoder_error;    /**< type 1 */
    uint32_t sensorless_error; /**< type 2 */
    uint32_t controller_error; /**< type 3 */
    uint32_t system_error;     /**< type 4 */
    uint32_t axis_error;       /**< type 5 */
} jsdk_fault_info_t;

/** 读取缓存的故障信息（不发起总线交互）。 */
JSDK_API jsdk_status_t jsdk_joint_get_fault_info(const jsdk_joint_t *j, jsdk_fault_info_t *info);

/** 主动发起 QUERY_ERROR(0x45) 六次查询并填充 info（配置阶段 API，可阻塞）。 */
JSDK_API jsdk_status_t jsdk_joint_query_error_detail(jsdk_joint_t *j, jsdk_fault_info_t *info);

/* --------------------------------------------------------------------------
 * 13.1 故障码文本（诊断用；**不在 RT 路径**，不保证数据竞争安全）
 *
 * 三套错误编码来源不同，必须分开看（表均取自固件 `Firmware/autogen/interfaces.hpp`）：
 *
 *   a) **MIT 响应的 4-bit ErrorCode**（`fb.err_code`）—— 节流过的摘要，等价于
 *      固件 `ErrorCode::` 枚举；`uint8_t` 输入，超范围返回 "?"。
 *   b) **心跳的 5-bit 子系统位图**（`fb.hb_error`）—— bit0 axis / bit1 motor /
 *      bit2 encoder / bit3 controller / bit4 board。
 *   c) **32-bit 子系统错误位图**（`jsdk_fault_info_t.*_error`，来自 0x45）——
 *      位名与固件枚举逐值对应；v8 只用到 bit 0、6..13、17..20。
 *
 * ⚠ **两族词汇的 c) 位号不是同一套**：
 *   - ODrive 词汇：ODrive `Axis::Error` 位号（`jsdk_axis_error_bit_name()`）；
 *   - MIT 扁平词汇：固件把**全部**故障压进 `controller.fault`（`foc.h` 的
 *     `FAULT_*`），0x45 的 type 0/3/4/5 都只是它的切片，位 0..8 = 母线过压 /
 *     相过流 / 急停 / 位置跟随 / 母线欠压 / MOS 过温 / 电机过温 / 堵转 / 绕组过载
 *     （`jsdk_mit_fault_bit_name()`）。用 ODrive 的表去解它会把 **STALL(bit 7)**
 *     读成 `SENSORLESS_ESTIMATOR_FAILED`、把 **OVERLOAD(bit 8)** 读成
 *     `ENCODER_FAILED` —— 两个新保护位（固件 1.1.1 / 1.1.2）都会踩到。
 *   `jsdk_joint_describe_fault()` 已按本关节的 `dev_family` 自动选表。
 *
 * 这三个的**语义层级**完全不同（4-bit 是摘要，32-bit 是明细），不要互相比对。
 * ------------------------------------------------------------------------ */

/** @return MIT 4-bit ErrorCode 的名称（如 "CAN_TIMEOUT"）；未定义的取值返回 "unknown"。 */
JSDK_API const char *jsdk_joint_error_string(uint8_t mit_err_code);

/** 心跳 5-bit 子系统位名（bit 0..4）；越界返回 NULL。 */
JSDK_API const char *jsdk_hb_error_bit_name(unsigned bit);

/**
 * 找到 32-bit 错误位图里**最低**的置位，并返回其名称。
 * @param bit_out 可选输出：位号（0..21）
 * @return 名称；`value == 0` 返回 NULL（“无错误”）
 */
JSDK_API const char *jsdk_axis_error_first(uint32_t value, unsigned *bit_out);

/** 32-bit 错误位名（bit 0..21）；越界或未使用位返回 NULL。 */
JSDK_API const char *jsdk_axis_error_bit_name(unsigned bit);

/**
 * MIT 扁平词汇固件的**原始故障位图**位名（`controller.fault`，`foc.h` 的 `FAULT_*`）。
 *
 * ⚠ 与 `jsdk_axis_error_bit_name()` **不是同一套位**，不可混用：
 *   bit 0 母线过压 / 1 相过流 / 2 急停 / 3 位置跟随 / 4 母线欠压 /
 *   5 MOS 过温 / 6 电机过温 / 7 堵转（STALL）/ 8 绕组过载（OVERLOAD）。
 *   7、8 是固件 1.1.1 / 1.1.2 才新增的保护位。
 *
 * @return 位名；越界或固件未定义的位返回 NULL（不编名字）。
 */
JSDK_API const char *jsdk_mit_fault_bit_name(unsigned bit);

/** 同 `jsdk_axis_error_first()`，但用 MIT 故障位图；`value == 0` 返回 NULL。 */
JSDK_API const char *jsdk_mit_fault_first(uint32_t value, unsigned *bit_out);

/**
 * 固件 `AxisState`（0..16）的名称 —— 这是 `axis0.current_state` 的取值空间，
 * 与 `jsdk_modestate_t`（ModeState nibble，0..7）**不是同一个枚举**。
 * 注意 state = 16 无法装进心跳的 4 bit，只能从描述符端点读到（固件问题 F11，
 * 见 `docs/FIRMWARE_ISSUES.zh-CN.md`）。
 */
JSDK_API const char *jsdk_can_axis_state_name(uint8_t can_axis_state);

/**
 * 把关节的故障状态写成人可读的一行（CLI / 日志用）。
 *
 * 形如：`axis_error=0x00100000(CAN_BUS_FAILED) mit_err=CAN_TIMEOUT hb=axis|motor`
 * @param cap 建议 ≥ 128；始终 NUL 结尾
 * @return 写入的字符数（不含结尾 NUL）；参数非法返回 0
 */
JSDK_API int jsdk_joint_describe_fault(const jsdk_joint_t *j, char *buf, size_t cap);


/** 故障回调函数类型（传给 @ref jsdk_context_set_fault_callback）。 */
typedef void (*jsdk_fault_callback_t)(jsdk_joint_t *j, const jsdk_fault_info_t *info,
                                      void *user);

/**
 * 注册故障回调（**边沿触发**：只在“无故障 → 有故障”或故障位变化时调一次）。
 *
 * @param cb 传 `NULL` 即注销。
 * @warning RT 安全上下文（可能在 `cycle_begin/end` 里被调用）：禁止 sleep / malloc /
 *          加锁 / 打印，也不要回调 SDK 的阻塞 API。
 */
JSDK_API void jsdk_context_set_fault_callback(jsdk_context_t *ctx,
                                     jsdk_fault_callback_t cb, void *user);

/* ==========================================================================
 * 14. 参数访问（SDO 风格，映射到 PARAM_READ/WRITE 0x20 / 0x21）
 * ------------------------------------------------------------------------
 * 兼容说明：index 语义 = endpoint ID，subindex 保留固定 0。
 * Classic 模式下自动使用分段写；FD 模式自动使用批量读。
 * ======================================================================== */

typedef int jsdk_sdo_handle_t;

typedef enum {
    JSDK_SDO_IDLE = 0,
    JSDK_SDO_BUSY,
    JSDK_SDO_SUCCESS,
    JSDK_SDO_ERROR
} jsdk_sdo_state_t;

/** 创建参数槽位（每个关节最多 8 个，槽位 0 保留给故障详情自动读取）。
 *  @param subindex 保留参数，CYBERBEAST 恒为 0（端点 ID 是平铺的，无子索引）。
 *  @param size     缓冲区字节数；**0 = 从描述符自动推断类型长度**（推荐）。
 *  @return 句柄（0..7），失败返回 -1。 */
JSDK_API jsdk_sdo_handle_t jsdk_joint_sdo_create(jsdk_joint_t *j, uint16_t ep_id,
                                        uint8_t subindex, size_t size);

/** 按路径名创建参数槽位（动态描述符的自然用法）。未命中返回 -1。 */
JSDK_API jsdk_sdo_handle_t jsdk_joint_sdo_create_by_name(jsdk_joint_t *j, const char *path);
JSDK_API jsdk_sdo_state_t  jsdk_joint_sdo_state    (jsdk_joint_t *j, jsdk_sdo_handle_t h);

/** 参数槽位的**裸字节缓冲区**（长度 = data_size()，由描述符类型推断或创建时指定）。
 *
 *  ⚠ **字节序**：这里就是**线上字节**，不经过类型化解码 —— 参数值是
 *  **小端**（设备端把端点内存原样 memcpy 进/出载荷），而控制帧/查询响应才是大端。
 *  也就是说：`*(uint16_t *)(void *)jsdk_joint_sdo_data(...)` 在本项目支持的平台
 *  （x86 / ARM，均小端）上直接可用，但**把这段字节发到别处前要知道它是小端**。
 *  不想碰裸字节就用 `jsdk_joint_param_get/set*()`（内部按类型做小端编解码）。
 *  证据与真机实测见 `src/proto_cyberbeast/cb_frame.h` 的 `cb_le_*` 说明。 */
JSDK_API uint8_t          *jsdk_joint_sdo_data     (jsdk_joint_t *j, jsdk_sdo_handle_t h);
JSDK_API size_t            jsdk_joint_sdo_data_size(jsdk_joint_t *j, jsdk_sdo_handle_t h);

/** 发起读/写（非阻塞，返回 0 表示已发起）。用 sdo_state() 轮询结果。 */
JSDK_API int jsdk_joint_sdo_read (jsdk_joint_t *j, jsdk_sdo_handle_t h);
JSDK_API int jsdk_joint_sdo_write(jsdk_joint_t *j, jsdk_sdo_handle_t h);

/** 通用类型化读/写。path 形如 "axis0.controller.config.mit_max_torque"，
 *  由运行时解析的描述符解析为端点 ID（见 §18）。
 *  未命中返回 JSDK_ERR_NOT_FOUND；类型不匹配返回 JSDK_ERR_PROTOCOL。
 *
 *  读的字节数由**描述符里的类型长度**决定，8 字节类型（`u64/i64/f64`，
 *  例如 `serial_number`、`axis0.motor.error`）也能读满：
 *  FD 链路一次请求完成；**Classic 链路会自动分两块**（设备侧把单次 `ReqLen`
 *  钳到 4），因此 Classic 上读 8 字节值的耗时约为 4 字节值的两倍。
 *  非标量类型（`object`/`json`/`endpoint_ref`）没有标量尺寸 → 返回
 *  `JSDK_ERR_UNSUPPORTED`（不做"读一半"）。 */
JSDK_API jsdk_status_t jsdk_joint_param_get(jsdk_joint_t *j, const char *path, jsdk_value_t *out);
JSDK_API jsdk_status_t jsdk_joint_param_set(jsdk_joint_t *j, const char *path, const jsdk_value_t *in);

/**
 * 调用描述符里声明的 **function 端点**（Fibre 方法），如 `clear_errors`、
 * `save_configuration`、`axis0.controller.move_incremental`、`oscilloscope.get_val`。
 *
 * @param j      关节
 * @param path   function 的完整路径（`jsdk_endpoint_lookup()` / CLI `ep-list` 可查）
 * @param in     入参数组，长度 `n_in`；**顺序必须与描述符 `inputs` 一致**。
 *               可传 NULL（等价 `n_in = 0`）。每项的 `type` 必须与描述符一致。
 * @param n_in   入参个数
 * @param out    出参数组，容量 `n_out`；传 NULL 表示不取返回值
 * @param n_out  `out` 的容量
 * @param out_got 输出：实际写入 `out` 的个数（可为 NULL）。**小于 `n_out` 是正常的**
 *               （函数出参比容量少）；大于容量会报 `JSDK_ERR_BUFFER_TOO_SMALL`。
 *
 * @par 线上序列（与 ODrive Fibre 语义一致）
 *   1. 逐个写 `inputs` —— 每个入参在描述符里都有**自己的端点 ID**，
 *      路径为 `<function_path>.<input_name>`；
 *   2. 写 **function 端点本身**（这一步触发设备侧执行）；
 *   3. 逐个读 `outputs`（同样各有独立端点 ID）。
 *
 * @par 端点自动发现（不依赖名字猜测）
 *   `inputs`/`outputs` 里的嵌套对象由描述符解析器**自动展平成带路径的端点**
 *   （如 `axis0.controller.move_incremental.displacement` → id 350）。
 *   本函数用 `<path>.<name>` 精确查表取 ID 与类型；查不到就在**发任何帧之前**
 *   返回 `JSDK_ERR_NOT_FOUND`（不做"只写一部分再发现不对"）。
 *
 * @par ⚠ function 端点没有 `access` 字段
 *   `jsdk_joint_param_set()` 会以"endpoint is read-only"拒绝它们 —— 本函数是
 *   **唯一**的调用通路，内部按 Fibre 语义放行（写 function = 执行）。
 *
 * @par ⚠ 后果自负（没有白名单，这是刻意的）
 *   参数**不校验**语义，只有描述符类型校验。以下函数会**立即**改变设备状态或
 *   使其失联，调用前请确认后果：
 *   | function | 后果 |
 *   |---|---|
 *   | `erase_configuration` | **擦除全部配置**，通常需重新标定 |
 *   | `reboot` / `enter_dfu_mode` / `enter_bootloader_mode` | **设备重启/断开**，本调用不会返回有效应答 |
 *   | `save_configuration` | 写 Flash（有磨损，勿在循环里调） |
 *   | `axis0.controller.move_incremental` | **会让电机运动** |
 *   | `axis0.encoder.set_linear_count` / `set_current_pos_zero` | **改变位置零点** |
 *   | `axis0.controller.start_anticogging_calibration` / `measure_inertia` | 长时间占用、电机会动 |
 *
 *   有**专用协议帧**的更常用功能仍然并存，可任选其一（两者等价）：
 *   `save_configuration` ↔ `CONFIG_SAVE(0x22)` / CLI `save`；
 *   `clear_errors` ↔ `CLEAR_ERRORS(0x65)` / CLI `fault-reset`；
 *   `reboot` ↔ `RESET_DEVICE(0x64)` / CLI `reset`；
 *   `set_current_pos_zero` ↔ `SET_ZERO(0x61)` / CLI `set-zero`。
 *
 * @par 阻塞与线程
 *   本函数**逐帧阻塞等应答**（配置阶段 API，与 `param_get/set` 同类），
 *   **不可**在 1 kHz 控制循环里调用。设备执行耗时长的函数（如惯性辨识）时，
 *   请在调用前把超时放宽（见 @ref jsdk_context_set_timeout_ms）。
 *
 * @note 出参个数以**描述符**为准，不是 `n_out`：多给容量不会写坏，少给会报错。
 *       想知道有多少个出参，可用 `jsdk_endpoint_lookup("<path>.<name>")` 逐个试。
 * @note 无入参无出参的函数（30 个里的 10 个，如 `save_configuration`、
 *       `axis0.mechanical_brake.engage`）直接 `jsdk_joint_ep_invoke(j, path, NULL, 0, NULL, 0, NULL)`。
 */
JSDK_API jsdk_status_t jsdk_joint_ep_invoke(jsdk_joint_t *j, const char *path,
                                            const jsdk_value_t *in, unsigned n_in,
                                            jsdk_value_t *out,      unsigned n_out,
                                            unsigned *out_got);

/* 类型化便利包装（实际端点中大量为整型：node_id/heartbeat_rate_ms 为 u32、
 * break_timeout 为 u16、requested_state 为 u8、enable_watchdog 为 bool） */
JSDK_API jsdk_status_t jsdk_joint_param_get_f32 (jsdk_joint_t *j, const char *path, float    *out);
JSDK_API jsdk_status_t jsdk_joint_param_set_f32 (jsdk_joint_t *j, const char *path, float     v);
JSDK_API jsdk_status_t jsdk_joint_param_get_u32 (jsdk_joint_t *j, const char *path, uint32_t *out);
JSDK_API jsdk_status_t jsdk_joint_param_set_u32 (jsdk_joint_t *j, const char *path, uint32_t  v);
JSDK_API jsdk_status_t jsdk_joint_param_get_i32 (jsdk_joint_t *j, const char *path, int32_t  *out);
JSDK_API jsdk_status_t jsdk_joint_param_get_bool(jsdk_joint_t *j, const char *path, int      *out);

/**
 * 批量读（混合类型）。FD 下按各端点类型长度自动分组打包到单帧（必要时拆多帧）；
 * Classic 下自动退化为逐条（固件对 Classic 批量请求恒回 ERR）。
 */
typedef struct {
    const char   *path;
    jsdk_value_t  value;   /**< 输出 */
    jsdk_status_t status;  /**< 输出：本条的结果 */
} jsdk_param_req_t;

/**
 * 批量读参数（**一次请求拿多个端点**，配置阶段 API，阻塞）。
 *
 * @param reqs 请求/结果数组（就地回填 `value` / `len` / `status`）；`n` ≤ 描述符
 *             允许的批量上限（见 `jsdk_param_req_t`）。
 * @note FD 下走设备原生批量读；**Classic 下无法批量**（一帧只能回 4 字节）⇒
 *       **自动退化为逐条读**，语义不变、只是慢（原因写在 `jsdk_context_last_error()`）。
 */
JSDK_API jsdk_status_t jsdk_joint_param_get_batch(jsdk_joint_t *j, jsdk_param_req_t *reqs, unsigned n);

/* ==========================================================================
 * 15. 分组与广播同步（仅 node_id 1..7 可被位掩码寻址）
 * ======================================================================== */

typedef struct {
    uint8_t node_id;
    double  pos_rad, vel_rad_s, kp, kd, tau_Nm;
} jsdk_group_target_t;

/**
 * 一条 CAN FD 帧同时驱动多个关节（槽位 = node_id，每槽 8 字节）。
 *
 * **调用时机**：必须在 `jsdk_context_cycle_begin()` 与 `jsdk_context_cycle_end()`
 * 之间调用一次。本调用自己就把帧发出去了（不走 cycle_end 的补发逻辑），并给组内
 * 每个关节打上"本周期已发"标记 —— 于是在 `cycle_end()` 不会再补发单播，
 * `n` 个关节就真的只占 **1 条帧**。在周期之外调用不会报错，但下一个
 * `cycle_begin()` 会清掉该标记，`cycle_end()` 因而又给每个关节补一条单播。
 *
 * 约束与行为：
 *   - 组内 node_id 必须 ∈ 1..7；≥8 的成员使本调用返回 JSDK_ERR_UNSUPPORTED
 *     （配置阶段会提前告警，见 configure()）；
 *   - 成员必须**已使能**（`tx_active`）、**已标定**，且当前模式为
 *     `JSDK_MODE_MIT` —— 否则返回 `JSDK_ERR_BAD_STATE`。最后一条很重要：本函数发的是
 *     MIT 帧，若关节正按 CSP/CSV/力矩模式驱动，一条 MIT 广播会把设备**悄悄切到
 *     MIT 输入模式**；
 *   - Classic 模式下仅支持"全员同一目标"（槽位 0，帧长 8 B），目标不一致时
 *     **自动降级为逐关节单播**；
 *   - 组内有成员的位形/速度/力矩/kp/kd 超出该关节量程时**不静默钳位**，同样降级为
 *     单播，让 §6.10 的策略（发安全帧）生效；
 *   - FD 路径上未被使用的槽位会被显式写入"零增益指令"。**切不可改为全零字节**：
 *     MIT 载荷的 0 是各字段的最小码（pos → −pos_max、tau → −tau_max），全零等于
 *     满力矩反向指令；
 *   - 降级是**正常结果**，不是失败：此时返回值仍是 `JSDK_OK`，原因文本在
 *     `jsdk_context_last_error()` 里（建议周期性打印一次，避免客户以为还是同步广播）；
 *   - **广播不回复**：本调用不更新任何反馈，反馈依赖心跳与后续单播查询。
 *     只驱动 1 个关节时请直接用 `jsdk_joint_set_mit()`：单播会带来 MIT 响应帧，
 *     而广播帧不会有响应。
 */
JSDK_API jsdk_status_t jsdk_group_set_mit(jsdk_context_t *ctx, const jsdk_group_target_t *targets,
                                 unsigned n);

/**
 * 成组使能 / 失能（`node_ids` 里每个节点**逐个单播**）。
 *
 * @note ⚠ 协议**没有**广播版 `START_MOTOR`/`STOP_MOTOR`，所以这不是“一条帧驱动 N 台”
 *       —— 与 @ref jsdk_group_set_mit() 的广播语义不同，别把它当同步使能。
 *       “无法广播，已改为逐个单播”会写进 `jsdk_context_last_error()`。
 * @note 返回 `JSDK_OK` 只表示**请求已排队**（`request_enable/disable` 语义），
 *       真正的状态变化由调用者的 `cycle_begin/cycle_end` 推进，看
 *       @ref jsdk_joint_is_enabled()。
 */
JSDK_API jsdk_status_t jsdk_group_enable (jsdk_context_t *ctx, const uint8_t *node_ids, unsigned n);
JSDK_API jsdk_status_t jsdk_group_disable(jsdk_context_t *ctx, const uint8_t *node_ids, unsigned n);

/* ==========================================================================
 * 16. 单位与标定
 * ------------------------------------------------------------------------
 * ⚠ **本后端的 scale 与 EtherCAT 版同名不同义**（迁移者最容易踩的一条）：
 *
 *   | | CAN / CyberBeast（本库） | EtherCAT 版 |
 *   |---|---|---|
 *   | 线上量 | 模式映射之后**已经是物理量**（MIT = 输出端 rad / rad·s⁻¹ / N·m） | 原始**编码器计数** |
 *   | `unit_scale_default()` | **恒等映射**（三个比例都是 `1.0`） | counts → rad 的真实比例 |
 *   | 什么时候需要 `_calc()` | 只有你**按计数驱动**时（例如用 `set_*_raw()` 下发自己约定的计数） | 总是需要 |
 *
 *   换句话说：**CAN 上基本不需要 scale** —— 只有在“把线上量当计数用”的时候才需要。
 *   详见 `docs/UNITS.zh-CN.md`。
 * ======================================================================== */

typedef struct {
    double pos_counts_to_rad;    /**< 输出端：1 命令单位 = N rad（CAN 默认 1.0 = 恒等） */
    double vel_counts_to_rad_s;  /**< 输出端：1 命令单位/s = N rad/s（CAN 默认 1.0） */
    double trq_to_Nm;            /**< 1 力矩单位 = N N·m（CAN 默认 1.0） */
    int    valid;                /**< 0 = 调用方并不知道这台电机的标定（**不是**“数据非法”）：
                                      本后端只看 `rated_trq > 0` 就置 1（见 `_default()`），
                                      `_calc()` 则在任一入参为 0 时置 0。
                                      置 0 会把关节的 `JSDK_JF_SCALE_INVALID` 粘滞位置起。 */
} jsdk_unit_scale_t;

/**
 * 取**本后端默认**的 scale（CAN 上是恒等映射）。
 *
 * @param rated_trq 额定力矩（N·m）；**只用来判断“调用方是否真的知道这台电机”**：
 *                  `> 0` → `valid = 1`，否则 `valid = 0`。三个比例恒为 `1.0`。
 * @note 为什么这里不是“从设备读标定”：本后端的线上量已经是物理量（`configure()`
 *       读回的标定值用于量程校验，不是用来换算的）。所以恒等映射不是“没实现”。
 * @note `scale == NULL` 时直接返回（不报错）。
 */
JSDK_API void jsdk_unit_scale_default(jsdk_unit_scale_t *scale, uint32_t rated_trq);

/**
 * 按**编码器计数**换算的 scale（面向“按计数驱动”的场景）。
 *
 * @param encoder_resolution 编码器每**电机**转的计数（CPR，正交后）
 * @param motor_rev          齿轮箱电机侧转数
 * @param shaft_rev          齿轮箱输出侧转数（`gear = shaft_rev / motor_rev`）
 * @param rated_torque       额定力矩（N·m）
 *
 * 公式（编码器装在**电机**侧）：
 * @verbatim
 *   pos_counts_to_rad = 2π × motor_rev / (encoder_resolution × shaft_rev)
 *   vel_counts_to_rad_s = pos_counts_to_rad
 *   trq_to_Nm         = rated_torque / 1000      （线力矩单位 = 0.1% 额定）
 * @endverbatim
 *
 * @note 任一参数为 0、或算出的比例不合理（≤0 或 > 1e12）→ `valid = 0`
 *       且三个比例**全部置 0**（**绝不猜**：宁可让调用方看见“无效”，也不要给一个错的换算）。
 * @note 常规用法（MIT/CSP/CSV/CST 的物理量 API）**不需要**调用本函数。
 */
JSDK_API void jsdk_unit_scale_calc(jsdk_unit_scale_t *scale,
                          uint32_t encoder_resolution,
                          uint32_t motor_rev,
                          uint32_t shaft_rev,
                          uint32_t rated_torque);

/**
 * 设置关节用的 scale，并同步 `JSDK_JF_SCALE_INVALID` 粘滞位。
 *
 * @param scale  `valid == 0` 时置位 `JSDK_JF_SCALE_INVALID`（提示“这个关节的标定不可信”），
 *               非 0 时清除该位。**不改动任何线上量**：本后端的物理量入口本来就直通。
 * @note 只是“告诉 SDK 你按什么比例在理解 raw 量”，不会触发总线交互。
 */
JSDK_API void jsdk_joint_set_scale(jsdk_joint_t *j, const jsdk_unit_scale_t *scale);

/**
 * 读回当前关节用的 scale（`configure()` 已按设备标定填好）。
 *
 * @param scale 输出；`j` 非法时写回 `jsdk_unit_scale_default(scale, 0)`（`valid = 0`），
 *              **不会**留下未初始化的结构体。
 */
JSDK_API void jsdk_joint_get_scale(const jsdk_joint_t *j, jsdk_unit_scale_t *scale);

/* ==========================================================================
 * 17. 文本与自检
 * ======================================================================== */

/**
 * 枚举 → 人类可读文本（诊断/日志用，**不在 RT 路径**）。
 *
 * @note 四个函数都**永不返回 NULL**：不认识的值返回 `"unknown-..."`，
 *       所以可以直接 `printf("%s", ...)`。返回的是**静态**字符串，不要 free。
 */
JSDK_API const char *jsdk_status_string(jsdk_status_t status);
JSDK_API const char *jsdk_axis_state_string(jsdk_axis_state_t state);
JSDK_API const char *jsdk_mode_string(jsdk_mode_t mode);
JSDK_API const char *jsdk_ep_type_string(jsdk_ep_type_t type);

/* ==========================================================================
 * 18. JSON 描述符与端点解析（动态；类型定义见 §5.5）
 * ------------------------------------------------------------------------
 * 与两个 EtherCAT 后端不同，本后端**没有编译期端点表**：端点 ID 完全来自
 * 运行时从设备读回的 JSON 描述符。因此不仅免除了端点 ID 漂移（实测 86%），
 * 也让客户能访问任意底层参数，无需依赖 SDK 发布新版本。
 * ======================================================================== */

/** 上下文本身所需字节数（**不含** desc.arena）。用于精确声明存储。 */
JSDK_API size_t jsdk_context_size(const jsdk_context_config_t *cfg);

/**
 * 估算描述符解析区所需字节数（保守上界）。
 * 典型值：RETAIN_ALL ≈ 25 KB；RETAIN_FILTERED（约 12 条路径）≈ 0.5 KB。
 * 建议先按本函数分配，运行后读 desc.arena_used 按实测缩容。
 *
 * @note RETAIN_FILTERED 下本函数给出的值基于 filter 字符串长度**估算**
 *       （前缀匹配的实际路径可能更长），已含余量；真实校验在解析时进行，
 *       不足会返回 JSDK_ERR_NO_MEMORY。
 * @note RETAIN_ALL 下无法预知端点数，本函数返回一个保守推荐值（32 KB）。
 */
JSDK_API size_t jsdk_desc_arena_size(const jsdk_desc_config_t *cfg);

/**
 * 下载并解析 JSON 描述符（阻塞式，仅可用于配置阶段，最长 timeout_ms）。
 *
 * 流程：一次 JSON_DESC_READ(0x24) 请求 → 设备自主流式回送 0x25 帧（每 ms 最多 50 帧）
 *      → SDK 逐帧增量解析（无递归、无 malloc、不需 41 KB 缓冲）→ 按 retain 策略入库。
 * 共享：同一总线上 (fw_version, crc) 相同的节点只下载一次（share_by_crc）。
 *
 * @warning 禁止在任一关节使能时调用：描述符帧会占满 TX 并挤掉控制帧，
 *          导致驱动器看门狗（break_timeout）触发 disarm。此时返回 JSDK_ERR_BAD_STATE。
 * @warning 本函数的 RX 排空不受 context_config.rx_burst_limit 限制。
 */
JSDK_API jsdk_status_t jsdk_context_desc_fetch(jsdk_context_t *ctx);

/** 非阻塞推进（MCU 主循环用）。返回 JSDK_ERR_BUSY 表示仍在进行中。 */
JSDK_API jsdk_status_t jsdk_context_desc_poll(jsdk_context_t *ctx, uint64_t app_time_ns);

/** 下载进度回调（配置阶段调用；允许慢速操作）。 */
/** 描述符下载进度回调函数类型（传给 @ref jsdk_context_set_desc_progress）。 */
typedef void (*jsdk_desc_progress_fn)(jsdk_context_t *ctx, uint32_t bytes_done,
                                      uint32_t bytes_total, void *user);

/**
 * 注册下载进度回调（**可选**，仅配置阶段用）。
 *
 * @param fn 传 `NULL` 即注销。回调在下载过程中被周期调用，可以画进度条。
 * @warning 回调内**不得**调用其它 SDK API（重入）。
 */
JSDK_API void jsdk_context_set_desc_progress(jsdk_context_t *ctx,
                                    jsdk_desc_progress_fn fn, void *user);

/** 描述符元信息。 */
typedef struct {
    uint32_t total_len;        /**< 设备侧 JSON 字节数 */
    uint16_t crc;              /**< VersionCRC —— 缓存与节点间共享的键 */
    uint32_t fw_version;       /**< QUERY_DEVICE_INFO(0x46) 的 fw 字段 */
    uint32_t hw_version;
    unsigned endpoint_count;   /**< 已保留（入 arena）的端点数 */
    unsigned parsed_total;     /**< 实际解析到的端点数（含未保留） */
    unsigned frames_rx;        /**< 消耗的 0x25 帧数 */
    unsigned bytes_scanned;
    uint8_t  complete;         /**< 1 = 扫描完整份；0 = filter 满足后提前终止。
                                    ⚠ complete == 0 时**不得**缓存原始 JSON（数据不完整） */
    uint8_t  mode_used;        /**< 实际生效的 jsdk_desc_mode_t */
    uint8_t  shared_hit;       /**< 1 = 复用了同总线其它节点已解析的结果 */
    uint8_t  raw_sink_failed;  /**< 1 = 原始字节流出出错或未安装（raw 缓存不可用） */
    unsigned retries;          /**< 本次下载**重发** `0x24` 请求的次数（“请求丢了”的直接证据）。
                                    ⚠ 大概率不是 0：真机 slcan 实测第一条请求会丢，
                                    重发救回属于正常；**持续**增长才是问题 */
} jsdk_desc_info_t;

/**
 * 读描述符元信息（不产生总线交互）。
 *
 * @note **描述符还没下载时返回 `JSDK_ERR_BAD_STATE`** —— 而不是给一份全 0 的
 *       “看起来像空的描述符”（那会让“没下载”和“设备描述符是空的”分不清）。
 * @note `retries` 是本次下载重发 `0x24` 请求的次数：非 0 说明**请求丢过**
 *       （真机 slcan 上很常见），持续增长才说明链路有问题。
 */
JSDK_API jsdk_status_t jsdk_context_get_desc_info(jsdk_context_t *ctx, jsdk_desc_info_t *info);

/** 名称 → 端点 ID / 类型 / 权限。未命中返回 JSDK_ERR_NOT_FOUND（**不猜、不近似**）。 */
JSDK_API jsdk_status_t jsdk_endpoint_lookup(jsdk_context_t *ctx, const char *path,
                                   uint16_t *ep_id, jsdk_ep_type_t *type,
                                   uint8_t *access);

/** 遍历已保留的端点（供 CLI `ep-list` / Python `Context.endpoints()` 使用）。
 *  回调返回非 0 即停止遍历。 */
/** 端点遍历回调：返回非 0 即停止遍历。 */
typedef int (*jsdk_endpoint_visit_fn)(void *user, const char *path, uint16_t ep_id,
                                      jsdk_ep_type_t type, uint8_t access);

/**
 * 遍历**已保留**的端点（顺序 = 描述符里的声明顺序，不保证字典序）。
 *
 * @param fn 回调；返回非 0 立即停止遍历（用于“找到就收工”）。
 * @note 一次遍历**不产生**总线交互（表已在内存里）。
 */
JSDK_API jsdk_status_t jsdk_endpoint_enumerate(jsdk_context_t *ctx,
                                      jsdk_endpoint_visit_fn fn, void *user);

/**
 * 原始描述符字节的“流出”（tee）回调。
 *
 * 下载过程中，SDK 在**解析之前**把每段 JSON 字节交给本回调；典型用途是直接
 * 写入外部 Flash 作为缓存（见 docs/PORTING.zh-CN.md §3）。SDK 自己不保留原始
 * JSON（全程流式解析，不需 41 KB 缓冲），因此这是应用获取原始字节的**唯一途径**。
 *
 * @param data   本次可用字节（**仅在回调期间有效**，必须立即复制或写入 Flash）
 * @param len    字节数
 * @param offset 本段在描述符中的偏移（便于写入 Flash 的固定偏移）
 * @return 0 = 成功；非 0 = 放弃（下载继续，但 desc_info.raw_sink_failed = 1，
 *              且此后不再调用本回调）
 *
 * @warning 在配置阶段（非 RT）调用，**允许阻塞**（例如等待 Flash 写入完成）。
 * @warning 必须配合 stop_when_satisfied = 0，否则流会被提前终止、缓存不完整。
 */
typedef int (*jsdk_desc_raw_sink_fn)(jsdk_context_t *ctx, const void *data,
                                     size_t len, uint32_t offset, void *user);

/** 安装（fn 非 NULL）或取消（fn = NULL）原始字节流出回调。 */
JSDK_API void jsdk_context_set_desc_raw_sink(jsdk_context_t *ctx,
                                    jsdk_desc_raw_sink_fn fn, void *user);

/* ---- 描述符缓存（避免每次上电重复下载 41 KB / 662 帧） ----
 *
 * 两条路线，按 Flash 预算与是否需要现场调参选择：
 *
 *   A) 缓存**已解析结果**：desc_export() 存起来 → 启动时 desc_import()。
 *      体积小（RETAIN_FILTERED 约 0.5 KB），但结果被 retain / filter_paths /
 *      SDK 内部格式三者绑定，应用封装头里必须把这三项也纳入失效键
 *      （见 docs/PORTING.zh-CN.md §3.6）。
 *
 *   B) 缓存**原始 JSON**（推荐）：安装 desc_raw_sink 把下载流同时写到 Flash
 *      （约 41 KB），启动时 desc_import_raw() 重新解析。只与
 *      (fw_version, desc_crc) 两个键绑定 —— 改 filter 或升级 SDK 均无需重新下载。
 *      ⚠ 必须 stop_when_satisfied = 0，且事后校验 desc_info.complete == 1。
 */
JSDK_API size_t        jsdk_desc_export_max_size(const jsdk_context_t *ctx);
/**
 * 把已解析的描述符导出成**紧凑格式**（路线 A：MCU 侧 Flash 缓存，免掉重复下载与解析）。
 *
 * @param buf 输出缓冲，`cap` 字节；不够返回 `JSDK_ERR_BUFFER_TOO_SMALL`（`out_len` 仍写需求值）。
 * @note 导出是**版本/参数相关**的：缓存只能配**相同的 retain / filter / max_endpoints /
 *       max_path_len** 组合用（这些写在缓存头里，@ref jsdk_context_desc_import() 会校验）。
 */
JSDK_API jsdk_status_t jsdk_context_desc_export(jsdk_context_t *ctx, void *buf, size_t cap,
                                       size_t *out_len);

/**
 * 导入 @ref jsdk_context_desc_export() 产出的**紧凑格式**（路线 A 的 Flash 缓存）。
 *
 * @note 只与**相同的 retain / filter / max_endpoints / max_path_len** 组合兼容
 *       （这些都在缓存头里，不一致 → `JSDK_ERR_BAD_STATE`，**不会**给你半份表）。
 * @note 导入成功后 `configure()` 不再下载描述符。
 * @note 要导入**设备原始 JSON**（改 filter 无需重下）请用
 *       @ref jsdk_context_desc_import_raw()。
 */
JSDK_API jsdk_status_t jsdk_context_desc_import(jsdk_context_t *ctx, const void *buf, size_t len);

/** 原始 JSON 的元信息提示（路线 B 必需）。由应用从自己的缓存头提供（PORTING §3.2）。 */
typedef struct {
    uint16_t crc;         /**< 描述符 VersionCRC（下载时从 desc_info.crc 取得并存入 Flash） */
    uint32_t fw_version;  /**< 设备固件版本（QUERY_DEVICE_INFO 0x46） */
} jsdk_desc_hint_t;

/**
 * 用**原始 JSON** 构建端点表（不经 CAN）。用于从 Flash 缓存恢复，见 PORTING §3。
 *
 * 与 jsdk_context_desc_import() 的区别：
 *   - import()     ：导入 SDK 自己的紧凑格式（export() 的产物），已解析、已按
 *                    retain 裁剪；只与相同的 retain/filter 组合兼容。
 *   - import_raw() ：导入设备原始 JSON，**按当前 cfg.desc 重新解析**
 *                    （retain / filter_paths 生效），因此改 filter 无需重新下载。
 *
 * @param hint 必需。传 NULL 返回 JSDK_ERR_INVALID_ARG。
 * @note 成功后描述符即视为已存在，configure() 不会再下载。
 * @note 截断/非法 JSON → JSDK_ERR_PARSE；arena 不足 → JSDK_ERR_NO_MEMORY。
 *       两种情况都**不留下部分结果**。
 */
JSDK_API jsdk_status_t jsdk_context_desc_import_raw(jsdk_context_t *ctx,
                                           const void *json, size_t len,
                                           const jsdk_desc_hint_t *hint);

#ifdef __cplusplus
}  /* extern "C" */
#endif

#endif /* JOINT_SDK_JOINT_SDK_H */

/* ---------- include/joint_sdk/jsdk_hal_builtin.h ---------- */
/**
 * @file    jsdk_hal_builtin.h
 * @brief   内置传输后端工厂（CYBERBEAST CAN 后端，可选编译）
 *
 * @details
 *  本头文件与 `joint_sdk.h` **相互独立**，仅在选择以下 CMake 选项时安装：
 *      JSDK_BUILD_HAL_SOCKETCAN    Linux  SocketCAN（含 CAN-FD + BRS）
 *      JSDK_BUILD_HAL_PCAN         Windows / macOS  PEAK PCAN-Basic
 *      JSDK_BUILD_HAL_SLCAN        serial slcan（CANable 等 USB-CAN 适配器）
 *      JSDK_BUILD_HAL_VIRTUAL      虚拟总线 + 驱动器行为模拟器（CI/仿真必需）
 *
 *  MCU 客户**看不到也不需要**本头文件：他们实现自己的 `jsdk_can_hal_t`。
 *
 * @par 与零 malloc 核心的关系
 *  内置后端位于零 malloc 核心**之外**，允许 malloc 操作系统句柄
 *  （socket fd / PCAN 句柄 / 串口 fd）。它们只在桌面平台编译。
 *
 * @par 典型用法
 *  @code
 *      jsdk_hal_handle_t *h = NULL;
 *      jsdk_context_config_t cfg;
 *      jsdk_context_config_default(&cfg);
 *      jsdk_hal_socketcan_open(&cfg.hal, &h, "can0", 1000000, 5000000);
 *      cfg.master_id = 1; cfg.is_fd = 1;
 *      jsdk_context_init((jsdk_context_t *)&store, &cfg);
 *      ...
 *      jsdk_hal_close(h);
 *  @endcode
 */

/* ==========================================================================
 * 符号导出（JSDK_API）
 * --------------------------------------------------------------------------
 * 静态链接时此宏为空，**不改变任何调用方代码**。
 * 构建**共享库**（`JSDK_BUILD_SHARED=ON`；Python 绑定与桌面工具需要）时：
 *   - Windows：必须是 `__declspec(dllexport/dllimport)`，否则默认不导出；
 *   - GCC/Clang：用 `visibility("default")` 显式放行，其余符号保持 hidden
 *     —— 这正是"符号同名、互斥链接"那条家族约束所需要的：内部符号
 *     （`cb_*` 等）不应该与 EtherCAT 版后端在同一进程里撞名。
 *
 * 由构建系统定义 `JSDK_SHARED`（构建库自身）或 `JSDK_SHARED_IMPORT`
 * （使用库的一方）；两者都不定义时就是静态链接。
 * ========================================================================== */
#if defined(JSDK_SHARED)
#  if defined(_WIN32)
#    define JSDK_API __declspec(dllexport)
#  elif defined(__GNUC__) || defined(__clang__)
#    define JSDK_API __attribute__((visibility("default")))
#  else
#    define JSDK_API
#  endif
#elif defined(JSDK_SHARED_IMPORT)
#  if defined(_WIN32)
#    define JSDK_API __declspec(dllimport)
#  else
#    define JSDK_API
#  endif
#else
#  define JSDK_API
#endif

#ifndef JOINT_SDK_JSDK_HAL_BUILTIN_H
#define JOINT_SDK_JSDK_HAL_BUILTIN_H


#ifdef __cplusplus
extern "C" {
#endif

/** 内置后端的实例句柄（不透明，由 open 分配、由 jsdk_hal_close 释放）。 */
typedef struct jsdk_hal_handle jsdk_hal_handle_t;

/* --------------------------------------------------------------------------
 * Linux SocketCAN
 * ------------------------------------------------------------------------ */

/**
 * 打开 SocketCAN 接口。
 * @param ifname       接口名，如 "can0" / "vcan0"
 * @param bitrate      仲裁段波特率（仅用于校验，实际由 ip link 配置）
 * @param data_bitrate CAN-FD 数据段波特率（0 = Classic）
 *
 * @note 位定时由内核负责：CAN 链路必须先以匹配的参数 up 起来，例如
 *       `ip link set can0 up type can bitrate 1000000 dbitrate 5000000 fd on`
 *       （或使用 `scripts/canfd_restart.sh`）。SDK 不修改链路参数。
 */
JSDK_API jsdk_status_t jsdk_hal_socketcan_open(jsdk_can_hal_t *hal, jsdk_hal_handle_t **out,
                                      const char *ifname,
                                      uint32_t bitrate, uint32_t data_bitrate);

/* --------------------------------------------------------------------------
 * PEAK PCAN-Basic（Windows / macOS）
 * ------------------------------------------------------------------------ */

/**
 * 打开 PEAK 通道。
 * @param channel 如 "PCAN_USBBUS1"。也接受简写 "can0" / "can1"
 *                （映射到 PCAN_USBBUS1 / PCAN_USBBUS2）。
 *
 * @note Windows 需要安装 PCAN-Basic 驱动；无需 PCANBasic.lib 链接（运行期加载）。
 */
JSDK_API jsdk_status_t jsdk_hal_pcan_open(jsdk_can_hal_t *hal, jsdk_hal_handle_t **out,
                                 const char *channel,
                                 uint32_t bitrate, uint32_t data_bitrate);

/* --------------------------------------------------------------------------
 * 串口 slcan（CANable / 兼容 USB-CAN 适配器）
 * ------------------------------------------------------------------------ */

/**
 * 打开 slcan 串口。
 * @param port 如 "COM5"（Windows）/ "/dev/ttyACM0"（Linux）
 * @param baud 串口波特率，如 115200 / 1000000（取决于适配器固件）
 * @param data_bitrate CAN FD 数据段速率（bps）：
 *         - **0 = 不碰适配器配置**（保持它当前的设置；与 SocketCAN 的
 *           “内核管链路、SDK 不插手”同一姿态）；
 *         - 非 0 = ▸**主动**向适配器发 `Y<n>` 设置数据段速率（即改适配器配置）。
 *           目前只收录 CANable 2.0 公认的两项：**2 000 000（`Y2`）与
 *           5 000 000（`Y5`）**；其它速率返回 `JSDK_ERR_UNSUPPORTED`
 *           —— `Y` 的索引是固件私有表，**不猜**（猜错就是把数据段速率设成
 *           别的值，现场只会看到“帧发不出去”）。要别的速率请用厂家工具先配好
 *           再传 0。
 *
 * @note 打开时会发 `C\r`（回到关闭态）→ `S\r`?（仅当指定了仲裁段速率）
 *       → `Y<n>\r`（仅 FD）→ `M0\r`（正常模式）→ `A1\r`（自动上报收到的帧）
 *       → `O\r`（打开通道）。`O` 不可省：Lawicel 语义下通道上电是关闭的。
 *       ⚠ `M0`/`A1` 也不可省：`A0` 时适配器**收到帧也不往主机推**，现场表现
 *       就是“心跳突然没了”，而关节其实在正常发 —— 厂商台架脚本同样先发这两条。
 * @note slcan 为 ASCII 行协议，Classic 实际约 100~500 fps，FD 单帧载荷更大、
 *       帧率更低；只建议用于配置、监控与低速 MIT 控制，高频控制请用
 *       SocketCAN / PCAN。
 * @note **支持 CAN FD**（CANable 2.0 的 `b/B/d/D` 帧前缀）。帧类型由
 *       `jsdk_can_frame_t.flags` 的 `JSDK_FRAME_FD` / `JSDK_FRAME_BRS` 决定，
 *       本后端不再有“后端级 FD 开关”。
 */
JSDK_API jsdk_status_t jsdk_hal_slcan_open(jsdk_can_hal_t *hal, jsdk_hal_handle_t **out,
                                  const char *port, uint32_t baud,
                                  uint32_t data_bitrate);

/**
 * 打开 slcan 串口，并**可选地设置适配器的仲裁段速率**。
 *
 * 与 @ref jsdk_hal_slcan_open 的唯一区别是多了 @p bitrate：
 *  - `bitrate == 0` ⇒ **完全不碰适配器配置**（等价于 `jsdk_hal_slcan_open()`，
 *    行为逐字节不变）；
 *  - 非 0 ⇒ 在打开序列里多一条 `S<n>`，把适配器切到该仲裁段速率。
 *
 * 打开序列变成：`C\r` → [`S<n>\r`] → [`Y<n>\r`] → `O\r`，**每条都等 ACK + 重发**
 * （与原来同一套 `sl_cmd_sync`）。`S` 必须在通道关闭（`C` 之后、`O` 之前）发，
 * 所以这件事只能发生在 `open` 里，事后补发是不行的 —— 这正是早先 CLI 的
 * `--bitrate` "有参数、无效果"的根因。
 *
 * @param bitrate 仲裁段速率（bps）。只接受 Lawicel 规范里的 9 档：
 *        10k / 20k / 50k / 100k / 125k / 250k / 500k / 800k / 1M；
 *        其它值返回 `JSDK_ERR_UNSUPPORTED`（`S9` 及以上是固件私有扩展，
 *        **不猜**）。
 *
 * @note **为什么不改原函数签名**：`jsdk_hal_slcan_open()` 是已发布的 ABI，
 *       加参数会改变符号签名、静默打破所有已编译的客户程序（ABI 噪音换来的
 *       只是少一个函数）。新能力放在 `_ex` 里，旧函数转调 `_ex(..., 0, ...)`。
 *
 * @note 与 @p data_bitrate 一样，这一步**会改适配器配置**（写它的 EEPROM/
 *       RAM 设置），所以同样是显式 opt-in。不指定就保持适配器原状 ——
 *       现场很多适配器已经被厂家工具配好了，默认去改它反而是破坏。
 */
JSDK_API jsdk_status_t jsdk_hal_slcan_open_ex(jsdk_can_hal_t *hal,
                                     jsdk_hal_handle_t **out,
                                     const char *port, uint32_t baud,
                                     uint32_t bitrate, uint32_t data_bitrate);

/* --- slcan 诊断（CLI / Python 绑定用；都只读，不动硬件状态） --- */

/**
 * 本后端的 slcan 实现是否支持 CAN FD。
 *
 * **恒为 1**：`d/D`（BRS=0）与 `b/B`（BRS=1）四个帧前缀属于 CANable 2.0
 * 固件对 Lawicel slcan 的扩展。保留成函数是为了让"能力自报"成为统一接口
 * （客户不必记住哪个后端支持什么）。
 */
JSDK_API int jsdk_hal_slcan_supports_fd(void);

/**
 * 上一次 `jsdk_hal_slcan_open()` 失败的**原因**（人可读，含 errno/错误码与建议）。
 *
 * @return 以 NUL 结尾的字符串；从未失败（或刚成功打开）时为空串 `""`
 *
 * 为什么需要它：打开失败时**没有句柄**可挂诊断信息（句柄已释放），返回码只有
 * `JSDK_ERR_INVALID_ARG` —— 现场（Ubuntu 上忘了 `sudo` → `EACCES`）只能看到
 * “invalid-argument”，分不清**权限不足 / 设备不存在 / 被占用**。
 * 这条把 `strerror()` 与“下一步该做什么”一起带出来，例如：
 *
 * ```
 * open(/dev/ttyACM0, O_RDWR) 失败：Permission denied (errno=13)，
 * 权限不足：把当前用户加入 dialout 组（sudo usermod -aG dialout $USER，
 * 重新登录生效），或本次用 sudo 运行
 * ```
 *
 * @note 非线程安全（文件级缓冲，诊断用）；每次 `open()` 开头重置。
 */
JSDK_API const char *jsdk_hal_slcan_last_open_error(void);

/**
 * 取当前 FD 速率配置。
 * @param enabled 输出：是否已向适配器发过 `Y<n>`（0 = 没碰过适配器配置）
 * @param bitrate 输出：已设置的数据段速率（bps）；`enabled=0` 时为 0
 */
JSDK_API void jsdk_hal_slcan_fd_config(jsdk_hal_handle_t *h, int *enabled,
                                       uint32_t *bitrate);

/**
 * 取当前**仲裁段**速率配置（对应 `S<n>`）。
 * @param enabled 输出：是否已向适配器发过 `S<n>`（0 = 没碰过适配器配置）
 * @param bitrate 输出：已设置的仲裁段速率（bps）；`enabled=0` 时为 0
 *
 * @note `enabled=0` 不等于“速率未知”，而是“**我们没有改它**” —— 适配器可能
 *       有一个自己存着的速率（厂家工具设的）。这两件事必须分开讲，否则又会
 *       回到“CLI 说 1 Mbit、实际是适配器存的 500k”那种自相矛盾。
 */
JSDK_API void jsdk_hal_slcan_nominal_config(jsdk_hal_handle_t *h, int *enabled,
                                            uint32_t *bitrate);

/**
 * 取 FD 帧计数。
 * @param tx_fd 输出：主站发出的 FD 帧数
 * @param rx_fd 输出：收到的 FD 帧数
 *
 * @note `rx_fd == 0` 而 `tx_fd > 0` 通常意味着**对端在按 Classic 回**，
 *       或者适配器没进 FD 模式 —— 这比"反馈解析不出来"早一步指出现场问题。
 */
JSDK_API void jsdk_hal_slcan_fd_frames(jsdk_hal_handle_t *h, uint32_t *tx_fd,
                                       uint32_t *rx_fd);

/**
 * 取收发/错误计数（任一可为 NULL）。
 * @param tx 输出：成功发出的帧数
 * @param rx 输出：成功解出的帧数
 * @param malformed 输出：丢掉的行数（状态行、坏行都算）
 * @param acks 输出：`\r` 回执数
 * @param nacks 输出：`\a` 错误回执数
 */
JSDK_API void jsdk_hal_slcan_stats(jsdk_hal_handle_t *h, uint32_t *tx,
                                   uint32_t *rx, uint32_t *malformed,
                                   uint32_t *acks, uint32_t *nacks);

/* --------------------------------------------------------------------------
 * 虚拟总线 + 驱动器行为模拟器（CI / 离线仿真）
 * ------------------------------------------------------------------------ */

/**
 * 打开虚拟后端。虚拟后端自带一个简化固件模型：模式 nibble、看门狗计时与
 * disarm、量程钳位、SET_ZERO、CONFIG_SAVE、故障注入、Classic/FD 两套编码。
 *
 * @param node_spec 节点规格，`;` 分隔多个节点。**每个节点的起始数字是
 *                  `nodes[]` 下标（0 开始）**，不是 node_id；node_id 用
 *                  `id=` 设置（缺省下标 i 对应 node_id i+1）。
 *
 *                  支持的键：`id` `gear` `tconst` `pmax` `vmax` `kpmax` `kdmax`
 *                  `tmax` `hb` `timeout` `vb` `temp`；
 *                  无值键：`fd` / `classic` / `arm` / `disarm` / `enabled` / `disabled`。
 *
 *                  例：`"0:gear=16.5,pmax=12.5,vmax=65,tmax=50,hb=10,fd"`
 *                      `"0:id=1,gear=16.5,fd;1:id=2,gear=8,classic"`
 *
 *                  NULL 或空串 = 单节点（下标 0、node_id = 1、固件缺省参数）。
 * @return JSDK_OK；规格语法错误返回 JSDK_ERR_INVALID_ARG，内存不足返回 JSDK_ERR_NO_MEMORY
 */
JSDK_API jsdk_status_t jsdk_hal_virtual_open(jsdk_can_hal_t *hal, jsdk_hal_handle_t **out,
                                    const char *node_spec);

/**
 * 由**测试代码冒充设备**向主站注入一帧（走 SDK 的接收路径）。
 * 用于构造异常场景：心跳丢失、错误码、非法载荷、乱序响应等。
 */
JSDK_API jsdk_status_t jsdk_hal_virtual_inject(jsdk_hal_handle_t *h, const jsdk_can_frame_t *f);

/**
 * 取出主站（SDK）发出的下一帧，供断言使用（字节级对拍）。
 * @return 1 = 取到；0 = 队列为空。
 */
JSDK_API int jsdk_hal_virtual_capture(jsdk_hal_handle_t *h, jsdk_can_frame_t *f);

/** 令后续 N 次 send 失败（模拟总线错误）。fail = -1 表示全部失败。 */
JSDK_API void jsdk_hal_virtual_set_tx_fail(jsdk_hal_handle_t *h, int fail);

/** 累计因内部队列满而丢弃的注入帧数。 */
JSDK_API uint32_t jsdk_hal_virtual_dropped(const jsdk_hal_handle_t *h);

/** 推进模拟驱动器的时间轴（毫秒），用于测试看门狗超时。 */
JSDK_API void jsdk_hal_virtual_advance_ms(jsdk_hal_handle_t *h, uint32_t ms);

/**
 * 让虚拟后端的 `now_ms` **自己推进**时钟（每次调用 +1 ms，并顺带跑周期任务）。
 *
 * @par 为什么需要这个开关
 *  SDK 里有一批**阻塞式**配置阶段 API（`configure()` / `discover()` /
 *  `calibrate()` / `home()`），它们靠"等时间流逝"来轮询响应。而虚拟后端的
 *  时钟默认**只在** `jsdk_hal_virtual_advance_ms()` 里前进 —— 冻结时钟下这些
 *  API 会一直等到内部自旋上限，然后报 `stalled (frozen clock?)`。
 *
 *  打开自动推进后，仿真时钟的语义就与真实 HAL 的自由运行计数器一致，
 *  `jsdk-cli --if virtual`、Python 绑定、离线脚本都能**像连真机一样**直接调
 *  那些阻塞 API，不必自己写一层包装 HAL。
 *
 * @param enable 1 = 开启，0 = 关闭
 *
 * @warning **默认关闭**，且必须保持默认：`tests/test_joint.c` 用冻结时钟验证
 *          非阻塞路径（"时钟不前进时 SDK 也不能卡住"）。测试里要主动打开它
 *          才能跑配置阶段。
 */
JSDK_API void jsdk_hal_virtual_set_autotick(jsdk_hal_handle_t *h, int enable);

/* --------------------------------------------------------------------------
 * 通用
 * ------------------------------------------------------------------------ */

/** 关闭并释放句柄（幂等，允许 NULL）。 */
JSDK_API jsdk_status_t jsdk_hal_close(jsdk_hal_handle_t *h);

#ifdef __cplusplus
}  /* extern "C" */
#endif

#endif /* JOINT_SDK_JSDK_HAL_BUILTIN_H */


#endif /* JSDK_CAN_AMALGAM_H */
