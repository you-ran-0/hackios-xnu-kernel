/*
 * SM8250-AB (kona / c2q) Adreno 650v3 (0x06050002) private register & HFI definitions.
 *
 * All physical addresses verified against Note 20 Ultra backup/live.dtb, backup/iomem.txt,
 * and mainline Linux v6.14 (sm8250.dtsi, a6xx_catalog.c, a6xx_gmu.c, a6xx_hfi.c, a6xx_gpu.c).
 * Completely isolated from bsd/dev/adreno8/.
 */
#ifndef _DEV_ANNIBALE_C2Q_ADRENO6_PRIVATE_H
#define _DEV_ANNIBALE_C2Q_ADRENO6_PRIVATE_H

#include <kern/clock.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <stdbool.h>
#include <stdint.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t va);
extern void loader_log_line(const char *line);
extern bool disable_serial_output;
extern bool disable_kprintf_output;
extern const uint8_t *annibale_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

/* Physical MMIO blocks (SM8250 / c2q) */
#define C2Q_CMD_DB_PHYS                 0x80860000UL
#define C2Q_CMD_DB_SIZE                 0x00020000UL
#define C2Q_QFPROM_PHYS                 0x00780000UL
#define C2Q_QFPROM_SIZE                 0x00005000UL
#define C2Q_GCC_PHYS                    0x00100000UL
#define C2Q_GCC_SIZE                    0x00080000UL
#define C2Q_GPUCC_PHYS                  0x03d90000UL
#define C2Q_GPUCC_SIZE                  0x00009000UL
#define C2Q_RSC_DRV2_PHYS               0x18220000UL
#define C2Q_RSC_DRV2_SIZE               0x00010000UL
#define C2Q_SMMU_PHYS                   0x03da0000UL
#define C2Q_SMMU_SIZE                   0x00010000UL
#define C2Q_RSCC_PHYS                   0x03de0000UL
#define C2Q_RSCC_SIZE                   0x00010000UL
#define C2Q_PDC_PHYS                    0x0b290000UL
#define C2Q_PDC_SIZE                    0x00010000UL
#define C2Q_GMU_PHYS                    0x03d6a000UL
#define C2Q_GMU_SIZE                    0x00030000UL
#define C2Q_KGSL_PHYS                   0x03d00000UL
#define C2Q_KGSL_SIZE                   0x00040000UL
#define C2Q_ZAP_PHYS                    0x9031a000ULL
#define C2Q_ZAP_SIZE                    0x00002000U

/* Verified A650v3 identity & UBWC parameters */
#define C2Q_A650_CHIP_ID                0x06050002u
#define C2Q_A650_GMU_CHIP_ID            0x06050200u /* (id&0xffff0000)|((id<<4)&0xf000)|((id<<8)&0x0f00) */
#define C2Q_A650_GMEM_SIZE              0x00120000u /* 1 MiB + 128 KiB */
#define C2Q_A650_HBB                    16u
#define C2Q_A650_GMU_CGC_MODE           0x00020202u
#define C2Q_A650_PRIM_FIFO_THRESH       0x00300200u
#define C2Q_A650_UCHE_TRAP_BASE         0x1fffffffff000ULL

/* GCC & GPUCC offsets */
#define GCC_GPLL0_MODE                  0x52000UL
#define GCC_GPU_MEMNOC_GFX_CBCR         0x7100cUL
#define GCC_GPU_SNOC_DVM_GFX_CBCR       0x71018UL
#define GCC_DDRSS_GPU_AXI_CBCR          0x71154UL

#define GPUCC_GX_GDSCR                  0x100cUL
#define GPUCC_GX_GMU_CBCR               0x1064UL
#define GPUCC_CX_GDSCR                  0x106cUL
#define GPUCC_AHB_CBCR                  0x1078UL
#define GPUCC_CRC_AHB_CBCR              0x107cUL
#define GPUCC_CX_GMU_CBCR               0x1098UL
#define GPUCC_CXO_CBCR                  0x109cUL
#define GPUCC_GMU_RCGR                  0x1120UL

#define GDSC_SW_COLLAPSE                (1u << 0)
#define GDSC_PWR_ON                     (1u << 31)
#define CBCR_ENABLE                     (1u << 0)
#define CBCR_CLK_OFF                    (1u << 31)
#define RCG_UPDATE                      (1u << 0)
#define RCG_ROOT_OFF                    (1u << 31)

/* SMMUv500 (ARM SMMUv2, 4 KiB granule, 39-bit VA, 36-bit PA) */
#define C2Q_SMMU_GRANULE                4096u
#define C2Q_SMMU_PHYS_LIMIT             (1ULL << 36)
#define C2Q_SMMU_VA_LIMIT               (1ULL << 39)
#define C2Q_SMMU_SCR0                   0x000u
#define C2Q_SMMU_IDR0                   0x020u
#define C2Q_SMMU_IDR1                   0x024u
#define C2Q_SMMU_IDR2                   0x028u
#define C2Q_SMMU_IDR7                   0x03cu
#define C2Q_SMMU_SGFSR                  0x048u
#define C2Q_SMMU_TLBIALLNSNH            0x068u
#define C2Q_SMMU_TLBGSYNC               0x070u
#define C2Q_SMMU_TLBGSTATUS             0x074u
#define C2Q_SMMU_SMR(n)                 (0x800u + 4u * (n))
#define C2Q_SMMU_S2CR(n)                (0xc00u + 4u * (n))
#define C2Q_SMMU_CBAR(n)                (4u * (n))
#define C2Q_SMMU_CBA2R(n)               (0x800u + 4u * (n))
#define C2Q_SMMU_CB_SCTLR               0x000u
#define C2Q_SMMU_CB_ACTLR               0x004u
#define C2Q_SMMU_CB_TCR2                0x010u
#define C2Q_SMMU_CB_TTBR0               0x020u
#define C2Q_SMMU_CB_TTBR1               0x028u
#define C2Q_SMMU_CB_TCR                 0x030u
#define C2Q_SMMU_CB_MAIR0               0x038u
#define C2Q_SMMU_CB_MAIR1               0x03cu
#define C2Q_SMMU_CB_PAR                 0x050u
#define C2Q_SMMU_CB_FSR                 0x058u
#define C2Q_SMMU_CB_FAR_LO              0x060u
#define C2Q_SMMU_CB_FAR_HI              0x064u
#define C2Q_SMMU_CB_FSYNR0              0x068u
#define C2Q_SMMU_CB_TLBIVA              0x600u
#define C2Q_SMMU_CB_TLBASID             0x610u
#define C2Q_SMMU_CB_TLBSYNC             0x7f0u
#define C2Q_SMMU_CB_TLBSTATUS           0x7f4u
#define C2Q_SMMU_CB_ATS1PR              0x800u
#define C2Q_SMMU_CB_ATSR                0x8f0u

#define C2Q_SMR_VALID                   (1u << 31)
#define C2Q_S2CR_FAULT                  (2u << 16)
#define C2Q_S2CR_SHCFG_NSH              (3u << 8)
#define C2Q_STAGE_1                     ((1u << 16) | (0xfu << 12) | (3u << 8))
#define C2Q_SCTLR_ON                    (1u | 2u | 4u | 32u)
#define C2Q_TCR_39_BITS                 (25u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23))
#define C2Q_TCR2_39_BITS                (1u | (1u << 4) | (7u << 15))
#define C2Q_MAIR0_NORMAL                0xf404ff44u
#define C2Q_FSR_ALL                     0xc00001feu
#define C2Q_PTE_TABLE                   3ULL
#define C2Q_PTE_RW_PRIV                 (3ULL | (3ULL << 8) | (1ULL << 10) | (1ULL << 11))
#define C2Q_PTE_RW_USER                 (3ULL | (1ULL << 6) | (3ULL << 8) | (1ULL << 10) | (1ULL << 11))
#define C2Q_PTE_RO_USER                 (3ULL | (1ULL << 6) | (1ULL << 7) | (3ULL << 8) | (1ULL << 10) | (1ULL << 11))
#define C2Q_PTE_XN                      (3ULL << 53)
#define C2Q_PTE_EXTERNAL                (1ULL << 55)

/* BO refusal codes matching iokit/Kernel/AnnibaleGPU.cpp (GPU_REFUSE_*). */
#define C2Q_BO_REFUSE_NOT_READY         1u
#define C2Q_BO_REFUSE_NO_RANGE          2u
#define C2Q_BO_REFUSE_NO_TABLE          3u

/* sm8250.dtsi stream IDs: GPU SID 0 mask 0x401, GMU SID 5 mask 0x400 */
#define C2Q_GPU_STREAM                  0u
#define C2Q_GPU_STREAM_MASK             0x401u
#define C2Q_GPU_CTX                     0u
#define C2Q_GPU_MATCH                   0u
#define C2Q_GMU_STREAM                  5u
#define C2Q_GMU_STREAM_MASK             0x400u
#define C2Q_GMU_CTX                     2u
#define C2Q_GMU_MATCH                   1u

/* GMU dword offsets relative to 0x03d6a000 (verified from Linux v6.14 a6xx_gmu.xml) */
#define GMU_REG(dw)                     (4u * (dw))
#define G_GX_SPTPRAC_CLOCK_CONTROL      GMU_REG(0x0080)
#define G_CM3_ITCM_START                GMU_REG(0x0c00)
#define G_CM3_DTCM_START                GMU_REG(0x1c00)
#define G_CORE_FW_VERSION               GMU_REG(0x2bf8)
#define G_ICACHE_CONFIG                 GMU_REG(0x4c00)
#define G_DCACHE_CONFIG                 GMU_REG(0x4c01)
#define G_SYS_BUS_CONFIG                GMU_REG(0x4c0f)
#define G_CM3_SYSRESET                  GMU_REG(0x5000)
#define G_CM3_BOOT_CONFIG               GMU_REG(0x5001)
#define G_CM3_FW_INIT_RESULT            GMU_REG(0x501c)
#define G_CM3_CFG                       GMU_REG(0x502d)
#define G_POWER_COUNTER_ENABLE          GMU_REG(0x5040)
#define G_POWER_COUNTER_SELECT_0        GMU_REG(0x5041)
#define G_PWR_COL_INTER_FRAME_CTRL      GMU_REG(0x50c0)
#define G_SPTPRAC_PWR_CLK_STATUS        GMU_REG(0x50d0)
#define G_RPMH_CTRL                     GMU_REG(0x50e8)
#define G_RPMH_POWER_STATE              GMU_REG(0x50ec)
#define G_FAL_INTF                      GMU_REG(0x50f0)
#define G_FALNEXT_INTF                  GMU_REG(0x50f1)
#define G_PWR_COL_CP_MSG                GMU_REG(0x5100)
#define G_PWR_COL_CP_RESP               GMU_REG(0x5101)
#define G_HFI_CTRL_STATUS               GMU_REG(0x5180)
#define G_HFI_SFR_ADDR                  GMU_REG(0x5182)
#define G_HFI_QTBL_INFO                 GMU_REG(0x5184)
#define G_HFI_QTBL_ADDR                 GMU_REG(0x5185)
#define G_HFI_CTRL_INIT                 GMU_REG(0x5186)
#define G_GMU2HOST_INTR_CLR             GMU_REG(0x5191)
#define G_GMU2HOST_INTR_INFO            GMU_REG(0x5192)
#define G_GMU2HOST_INTR_MASK            GMU_REG(0x5193)
#define G_HOST2GMU_INTR_SET             GMU_REG(0x5194)
#define G_HOST2GMU_INTR_CLR             GMU_REG(0x5195)
#define G_HOST2GMU_INTR_RAW_INFO        GMU_REG(0x5196)
#define G_GENERAL_7                     GMU_REG(0x51cc)
#define G_AO_HOST_INTERRUPT_CLR         GMU_REG(0x9304)
#define G_AO_HOST_INTERRUPT_STATUS      GMU_REG(0x9305)
#define G_AO_HOST_INTERRUPT_MASK        GMU_REG(0x9306)
#define G_RSCC_CONTROL_REQ              GMU_REG(0x9307)
#define G_RSCC_CONTROL_ACK              GMU_REG(0x9308)
#define G_AO_GMU_CGC_MODE_CNTL          GMU_REG(0x9309)
#define G_AO_GMU_CGC_DELAY_CNTL         GMU_REG(0x930a)
#define G_AO_GMU_CGC_HYST_CNTL          GMU_REG(0x930b)
#define G_AO_GPU_CX_BUSY_MASK           GMU_REG(0x930e)
#define G_AHB_FENCE_RANGE_0             GMU_REG(0x9311)

/* RSCC dword offsets relative to 0x03de0000 */
#define RSCC_RSC_STATUS0_DRV0           (4u * 0x0004u)
#define RSCC_PDC_SEQ_START_ADDR         (4u * 0x0008u)
#define RSCC_PDC_MATCH_VALUE_LO         (4u * 0x0009u)
#define RSCC_PDC_MATCH_VALUE_HI         (4u * 0x000au)
#define RSCC_PDC_SLAVE_ID_DRV0          (4u * 0x000bu)
#define RSCC_HIDDEN_TCS_CMD0_ADDR       (4u * 0x000du)
#define RSCC_HIDDEN_TCS_CMD0_DATA       (4u * 0x000eu)
#define RSCC_OVERRIDE_START_ADDR        (4u * 0x0100u)
#define RSCC_SEQ_BUSY_DRV0              (4u * 0x0101u)
#define RSCC_SEQ_MEM_0_DRV0             (4u * 0x0180u)

/* PDC dword offsets relative to 0x0b290000 (verified from Linux v6.14 a6xx.xml) */
#define PDC_GPU_ENABLE_PDC              (4u * 0x1140u)
#define PDC_GPU_SEQ_START_ADDR          (4u * 0x1148u)

/* GMU virtual addresses (aligned with Linux a6xx_gmu.c) */
#define C2Q_GMU_ICACHE_VA               0x00004000u
#define C2Q_GMU_ICACHE_SIZE             (16u * 1024u * 1024u - 16u * 1024u)
#define C2Q_GMU_DUMMY_VA                0x60000000u
#define C2Q_GMU_HFI_VA                  0x60001000u
#define C2Q_GMU_HFI_SIZE                (16u * 1024u)
#define C2Q_GMU_LOG_VA                  0x60005000u
#define C2Q_GMU_LOG_SIZE                (16u * 1024u)

/* GPU virtual addresses for Stage 5/6 bring-up & dynamic userland BO window */
#define C2Q_GPU_SQE_VA                  0x00200000ULL
#define C2Q_GPU_RB0_VA                  0x00240000ULL
#define C2Q_GPU_RB0_SIZE                (32u * 1024u)
#define C2Q_GPU_SCRATCH_VA              0x00260000ULL
#define C2Q_GPU_RPTR_VA                 0x00261000ULL
#define C2Q_GPU_SCRATCH_USER_VA         0x00262000ULL
#define C2Q_GPU_SCRATCH_FENCE_OFF       64u
#define C2Q_GPU_BO_START                0x01000000ULL
#define C2Q_GPU_BO_END                  0x100000000ULL

/* A6XX GPU dword offsets relative to 0x03d00000 (verified from Linux v6.14 a6xx.xml) */
#define A6_REG(dw)                      (4u * (dw))
#define A6_RBBM_GBIF_CLIENT_QOS_CNTL    A6_REG(0x0011)
#define A6_RBBM_GBIF_HALT               A6_REG(0x0016)
#define A6_RBBM_INTERFACE_HANG_INT_CNTL A6_REG(0x001f)
#define A6_RBBM_INT_CLEAR_CMD           A6_REG(0x0037)
#define A6_RBBM_INT_0_MASK              A6_REG(0x0038)
#define A6_RBBM_CLOCK_CNTL              A6_REG(0x00ae)
#define A6_RBBM_INT_0_STATUS            A6_REG(0x0201)
#define A6_RBBM_STATUS                  A6_REG(0x0210)
#define A6_RBBM_STATUS3                 A6_REG(0x0213)
#define A6_RBBM_PERFCTR_CNTL            A6_REG(0x0500)
#define A6_RBBM_PERFCTR_GPU_BUSY_MASKED A6_REG(0x050b)
#define A6_RBBM_NC_MODE_CNTL            A6_REG(0x0534)
#define A6_CP_RB_BASE                   A6_REG(0x0800)
#define A6_CP_RB_CNTL                   A6_REG(0x0802)
#define A6_CP_RB_RPTR_ADDR              A6_REG(0x0804)
#define A6_CP_RB_RPTR                   A6_REG(0x0806)
#define A6_CP_RB_WPTR                   A6_REG(0x0807)
#define A6_CP_SQE_CNTL                  A6_REG(0x0808)
#define A6_CP_HW_FAULT                  A6_REG(0x0821)
#define A6_CP_INTERRUPT_STATUS          A6_REG(0x0823)
#define A6_CP_PROTECT_STATUS            A6_REG(0x0824)
#define A6_CP_STATUS_1                  A6_REG(0x0825)
#define A6_CP_SQE_INSTR_BASE            A6_REG(0x0830)
#define A6_CP_ADDR_MODE_CNTL            A6_REG(0x0842)
#define A6_CP_APRIV_CNTL                A6_REG(0x0844)
#define A6_CP_PROTECT_CNTL              A6_REG(0x084f)
#define A6_CP_PROTECT(n)                A6_REG(0x0850u + (n))
#define A6_CP_SCRATCH_REG(n)            A6_REG(0x0883u + (n))
#define A6_CP_ROQ_THRESHOLDS_1          A6_REG(0x08c1)
#define A6_CP_ROQ_THRESHOLDS_2          A6_REG(0x08c2)
#define A6_CP_MEM_POOL_SIZE             A6_REG(0x08c3)
#define A6_CP_PERFCTR_CP_SEL0           A6_REG(0x08d0)
#define A6_CP_AHB_CNTL                  A6_REG(0x098d)
#define A6_VSC_ADDR_MODE_CNTL           A6_REG(0x0c01)
#define A6_UCHE_ADDR_MODE_CNTL          A6_REG(0x0e00)
#define A6_UCHE_MODE_CNTL               A6_REG(0x0e01)
#define A6_UCHE_WRITE_RANGE_MAX         A6_REG(0x0e05)
#define A6_UCHE_WRITE_THRU_BASE         A6_REG(0x0e07)
#define A6_UCHE_TRAP_BASE               A6_REG(0x0e09)
#define A6_UCHE_CACHE_WAYS              A6_REG(0x0e17)
#define A6_UCHE_FILTER_CNTL             A6_REG(0x0e18)
#define A6_UCHE_CLIENT_PF               A6_REG(0x0e19)
#define A6_GBIF_QSB_SIDE0               A6_REG(0x3c03)
#define A6_GBIF_QSB_SIDE1               A6_REG(0x3c04)
#define A6_GBIF_QSB_SIDE2               A6_REG(0x3c05)
#define A6_GBIF_QSB_SIDE3               A6_REG(0x3c06)
#define A6_GBIF_HALT                    A6_REG(0x3c45)
#define A6_GRAS_ADDR_MODE_CNTL          A6_REG(0x8601)
#define A6_RB_DBG_ECO_CNTL              A6_REG(0x8e04)
#define A6_RB_ADDR_MODE_CNTL            A6_REG(0x8e05)
#define A6_RB_NC_MODE_CNTL              A6_REG(0x8e08)
#define A6_VPC_ADDR_MODE_CNTL           A6_REG(0x9601)
#define A6_PC_DBG_ECO_CNTL              A6_REG(0x9e00)
#define A6_PC_ADDR_MODE_CNTL            A6_REG(0x9e01)
#define A6_VFD_ADDR_MODE_CNTL           A6_REG(0xa601)
#define A6_SP_ADDR_MODE_CNTL            A6_REG(0xae01)
#define A6_SP_NC_MODE_CNTL              A6_REG(0xae02)
#define A6_TPL1_ADDR_MODE_CNTL          A6_REG(0xb601)
#define A6_TPL1_NC_MODE_CNTL            A6_REG(0xb604)
#define A6_TPL1_BICUBIC_TABLE(n)        A6_REG(0xb608u + (n))
#define A6_HLSQ_ADDR_MODE_CNTL          A6_REG(0xbe05)
#define A6_RBBM_SECVID_TRUST_CNTL       A6_REG(0xf400)
#define A6_RBBM_SECVID_TSB_TRUSTED_BASE A6_REG(0xf800)
#define A6_RBBM_SECVID_TSB_TRUSTED_SIZE A6_REG(0xf802)
#define A6_RBBM_SECVID_TSB_CNTL         A6_REG(0xf803)
#define A6_RBBM_SECVID_TSB_ADDR_MODE    A6_REG(0xf810)

/* HFI v2 wire structures (exact match to Linux v6.14 a6xx_hfi.h) */
#define C2Q_HFI_MSG_CMD                 0u
#define C2Q_HFI_F2H_MSG_ERROR           100u
#define C2Q_HFI_F2H_MSG_ACK             126u
#define C2Q_HFI_H2F_MSG_BW_TABLE        3u
#define C2Q_HFI_H2F_MSG_PERF_TABLE      4u
#define C2Q_HFI_H2F_MSG_START           10u
#define C2Q_HFI_H2F_MSG_CORE_FW_START   14u
#define C2Q_HFI_H2F_MSG_GX_BW_PERF_VOTE 30u

struct c2q_hfi_qtbl_hdr {
	uint32_t version, size, qhdr0_offset, qhdr_size, num_queues, active_queues;
};

struct c2q_hfi_qhdr {
	uint32_t status, iova, type, size, msg_size, dropped;
	uint32_t rx_watermark, tx_watermark, rx_request, tx_request, read_index, write_index;
};

struct c2q_hfi_resp {
	uint32_t header, ret_header, error, payload[16];
};

struct c2q_hfi_perf_gx_level {
	uint32_t vote, acd, freq;
};

struct c2q_hfi_perf_level {
	uint32_t vote, freq;
};

struct c2q_hfi_perf_table {
	uint32_t header, num_gpu_levels, num_gmu_levels;
	struct c2q_hfi_perf_gx_level gx_votes[16];
	struct c2q_hfi_perf_level cx_votes[4];
};

struct c2q_hfi_bw_table {
	uint32_t header, bw_level_num, cnoc_cmds_num, ddr_cmds_num;
	uint32_t cnoc_wait_bitmask, ddr_wait_bitmask;
	uint32_t cnoc_cmds_addrs[6], cnoc_cmds_data[2][6];
	uint32_t ddr_cmds_addrs[8], ddr_cmds_data[16][8];
};

/* Shared driver context */
#define C2Q_MAX_LEVELS                  32u
#define C2Q_MAX_TABLES                  2064u
#define C2Q_L2_CACHE_SLOTS              2048u

struct c2q_pt_table {
	vm_offset_t va;
	uint64_t pa;
	uint32_t index;
	uint32_t level;
};

struct c2q_smmu_space {
	const char *name;
	uint32_t ctx;
	uint32_t match;
	uint32_t stream;
	uint32_t mask;
	struct c2q_pt_table tables[C2Q_MAX_TABLES];
	struct c2q_pt_table *l2_map[C2Q_L2_CACHE_SLOTS];
	uint32_t table_count;
	bool on;
};

struct c2q_gpu_buf {
	vm_offset_t va;
	size_t size;
	uint64_t iova;
};

struct c2q_a650_ctx {
	vm_offset_t gcc, gpucc, rsc_drv2, smmu, rscc, pdc, gmu, kgsl;
	uint32_t smmu_page, smmu_pages, smmu_ctxs, smmu_matches;

	uint16_t gfx_lvls[C2Q_MAX_LEVELS], cx_lvls[C2Q_MAX_LEVELS], mx_lvls[C2Q_MAX_LEVELS];
	uint32_t gfx_cnt, cx_cnt, mx_cnt;
	uint32_t bcm_mc0, bcm_sh0, bcm_acv, bcm_cn0;

	struct c2q_smmu_space gmu_sp, gpu_sp;
	struct c2q_gpu_buf gmu_icache, gmu_dummy, gmu_hfi, gmu_log;
	struct c2q_gpu_buf sqe_bo, rb0_bo, scratch_bo, rptr_bo;
	uint32_t hfi_seq;
	uint32_t rb0_wptr;
	uint32_t smmu_ok;
	uint32_t gpu_freq_idx;
	bool gmu_up;
	bool gx_up;
	bool oob_held;
	bool s6_ok;
};

extern const uint32_t c2q_a650_gpu_hz[8];

static inline uint32_t
c2q_pm4_parity(uint32_t val)
{
	return (0x9669u >> (0xfu & (val ^ (val >> 4) ^ (val >> 8) ^ (val >> 12) ^
	    (val >> 16) ^ (val >> 20) ^ (val >> 24) ^ (val >> 28)))) & 1u;
}

static inline uint32_t
c2q_pm4_pkt4(uint32_t reg_dw, uint32_t cnt)
{
	return 0x40000000u | (cnt & 0x7fu) | (c2q_pm4_parity(cnt) << 7) |
	    ((reg_dw & 0x3ffffu) << 8) | (c2q_pm4_parity(reg_dw) << 27);
}

static inline uint32_t
c2q_pm4_pkt7(uint32_t opcode, uint32_t cnt)
{
	return 0x70000000u | (cnt & 0x7fffu) | (c2q_pm4_parity(cnt) << 15) |
	    ((opcode & 0x7fu) << 16) | (c2q_pm4_parity(opcode) << 23);
}

void c2q_gpu_say(const char *format, ...) __printflike(1, 2);
void c2q_a650_clean_range(vm_offset_t va, size_t len);
void c2q_a650_inval_range(vm_offset_t va, size_t len);
void c2q_a650_udelay(uint32_t us);

static inline uint32_t
g_rd(vm_offset_t base, vm_offset_t off)
{
	uint32_t v = *(volatile uint32_t *)(base + off);
	__builtin_arm_dsb(0xf);
	return v;
}

static inline void
g_wr(vm_offset_t base, vm_offset_t off, uint32_t v)
{
	*(volatile uint32_t *)(base + off) = v;
	__builtin_arm_dsb(0xf);
}

static inline void
g_wr64(vm_offset_t base, vm_offset_t off, uint64_t v)
{
	g_wr(base, off, (uint32_t)v);
	g_wr(base, off + 4u, (uint32_t)(v >> 32));
}

bool c2q_a650_pt_ensure(struct c2q_smmu_space *sp, uint64_t iova);
uint64_t *c2q_a650_pt_entry(struct c2q_smmu_space *sp, uint64_t iova);
bool c2q_a650_smmu_cb_sync(struct c2q_a650_ctx *c, uint32_t cb);
bool c2q_a650_smmu_tlb_inval_range(struct c2q_a650_ctx *c, struct c2q_smmu_space *sp, uint64_t va, uint64_t size);
void c2q_a650_smmu_dump_fault(struct c2q_a650_ctx *c, struct c2q_smmu_space *sp);
bool c2q_a650_hfi_set_freq(struct c2q_a650_ctx *c, uint32_t freq_idx, uint32_t bw_idx);
bool c2q_a650_rb0_push_locked(struct c2q_a650_ctx *c, const uint32_t *words, uint32_t n);

bool c2q_a650_stage2_cx(struct c2q_a650_ctx *c);
bool c2q_a650_stage3_smmu(struct c2q_a650_ctx *c);
bool c2q_a650_stage4_gmu(struct c2q_a650_ctx *c);
bool c2q_a650_stage5_gx_zap(struct c2q_a650_ctx *c);
bool c2q_a650_stage6_rb0_test(struct c2q_a650_ctx *c);
bool c2q_a650_stage7_service(struct c2q_a650_ctx *c);

/* AnnibaleGPU C ABI backend (c2q_adreno6_gpu.c) */
bool c2q_gpu_backend_start(struct c2q_a650_ctx *c);
bool c2q_gpu_ready(void);
bool c2q_gpu_accepting(void);
bool c2q_gpu_parameter(uint32_t which, uint64_t *value);
uint64_t c2q_gpu_address(uint64_t size, uint32_t *refusal);
void c2q_gpu_address_free(uint64_t address, uint64_t size);
void c2q_gpu_space(uint64_t *used, uint32_t *live, uint64_t *largest, unsigned *holes,
    unsigned *most, uint64_t *lost, uint32_t *refused);
bool c2q_gpu_map(uint64_t address, uint64_t phys, bool read_only);
bool c2q_gpu_mapped(void);
bool c2q_gpu_unmap(uint64_t address, uint64_t size);
void c2q_gpu_to_memory(void *start, uint64_t size);
int32_t c2q_gpu_context_acquire(uint32_t prio);
void c2q_gpu_context_release(int32_t slot);
bool c2q_gpu_context_healthy(int32_t slot);
uint32_t c2q_gpu_context_faults(int32_t slot);
uint32_t c2q_gpu_submit_slot(int32_t slot, const uint64_t *addresses, const uint32_t *words, uint32_t count);
bool c2q_gpu_done(uint32_t fence);
uint32_t c2q_gpu_irqs(void);
void c2q_gpu_pause(uint32_t seen, uint32_t poll_us, uint32_t longest_us);
uint32_t c2q_gpu_retired(void);
uint32_t c2q_gpu_retired_for(uint32_t fence);
bool c2q_gpu_progress(uint64_t *sig);
uint32_t c2q_gpu_last_for(int32_t slot);
uint32_t c2q_gpu_depth_target(int32_t slot, uint32_t depth);
void c2q_gpu_speed(uint32_t *mhz, uint32_t *changes);
void c2q_gpu_busy_total(uint64_t *microseconds);
void c2q_gpu_speed_idle(void);
void c2q_gpu_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7]);
void c2q_gpu_report(const char *why);
bool c2q_gpu_recover(void);
void c2q_gpu_stop(void);

#endif
