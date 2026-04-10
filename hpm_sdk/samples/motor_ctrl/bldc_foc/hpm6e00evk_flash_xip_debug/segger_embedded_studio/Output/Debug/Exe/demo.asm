
Output/Debug/Exe/demo.elf:     file format elf32-littleriscv


Disassembly of section .init._start:

80003000 <_start>:
#define L(label) .L_start_##label

START_FUNC _start
        .option push
        .option norelax
        lui     gp,     %hi(__global_pointer$)
80003000:	800041b7          	lui	gp,0x80004
        addi    gp, gp, %lo(__global_pointer$)
80003004:	89818193          	addi	gp,gp,-1896 # 80003898 <__global_pointer$>
        lui     tp,     %hi(__thread_pointer$)
80003008:	01200237          	lui	tp,0x1200
        addi    tp, tp, %lo(__thread_pointer$)
8000300c:	05020213          	addi	tp,tp,80 # 1200050 <__SEGGER_RTL_locale_ptr>
        .option pop

        csrw    mstatus, zero
80003010:	30001073          	csrw	mstatus,zero
        csrw    mcause, zero
80003014:	34201073          	csrw	mcause,zero

#ifdef __riscv_flen
    /* Enable FPU */
    li t0, CSR_MSTATUS_FS_MASK
80003018:	6299                	lui	t0,0x6
    csrrs t0, mstatus, t0
8000301a:	3002a2f3          	csrrs	t0,mstatus,t0

    /* Initialize FCSR */
    fscsr zero
8000301e:	00301073          	fscsr	zero
    la t0, _stack_safe
    mv sp, t0
    call _init_ext_ram
#endif

        lui     t0,     %hi(__stack_end__)
80003022:	002402b7          	lui	t0,0x240
        addi    sp, t0, %lo(__stack_end__)
80003026:	00028113          	mv	sp,t0

#ifdef CONFIG_NOT_ENABLE_ICACHE
        call    l1c_ic_disable
#else
        call    l1c_ic_enable
8000302a:	64e010ef          	jal	80004678 <l1c_ic_enable>
#endif
#ifdef CONFIG_NOT_ENABLE_DCACHE
        call    l1c_dc_invalidate_all
        call    l1c_dc_disable
#else
        call    l1c_dc_enable
8000302e:	616010ef          	jal	80004644 <l1c_dc_enable>
        call    l1c_dc_invalidate_all
80003032:	5b4040ef          	jal	800075e6 <l1c_dc_invalidate_all>

#ifndef __NO_SYSTEM_INIT
        //
        // Call _init
        //
        call    _init
80003036:	0fe040ef          	jal	80007134 <_init>

8000303a <.Lpcrel_hi0>:
        // Call linker init functions which in turn performs the following:
        // * Perform segment init
        // * Perform heap init (if used)
        // * Call constructors of global Objects (if any exist)
        //
        la      s0, __SEGGER_init_table__       // Set table pointer to start of initialization table
8000303a:	8000a437          	lui	s0,0x8000a
8000303e:	f8840413          	addi	s0,s0,-120 # 80009f88 <__SEGGER_RTL_ascii_ctype_map+0x80>

80003042 <.L_start_RunInit>:
L(RunInit):
        lw      a0, (s0)                        // Get next initialization function from table
80003042:	4008                	lw	a0,0(s0)
        add     s0, s0, 4                       // Increment table pointer to point to function arguments
80003044:	0411                	addi	s0,s0,4
        jalr    a0                              // Call initialization function
80003046:	9502                	jalr	a0
        j       L(RunInit)
80003048:	bfed                	j	80003042 <.L_start_RunInit>

8000304a <__SEGGER_init_done>:
        // Time to call main(), the application entry point.
        //

#ifndef NO_CLEANUP_AT_START
    /* clean up */
    call _clean_up
8000304a:	09e010ef          	jal	800040e8 <_clean_up>

8000304e <.Lpcrel_hi1>:
    #define HANDLER_S_TRAP irq_handler_s_trap
#endif

#if !defined(USE_NONVECTOR_MODE) || (USE_NONVECTOR_MODE == 0)
    /* Initial machine trap-vector Base */
    la t0, __vector_table
8000304e:	000002b7          	lui	t0,0x0
80003052:	00028293          	mv	t0,t0
    csrw mtvec, t0
80003056:	30529073          	csrw	mtvec,t0
#if defined (USE_S_MODE_IRQ)
    la t0, __vector_s_table
    csrw stvec, t0
#endif
    /* Enable vectored external PLIC interrupt */
    csrsi CSR_MMISC_CTL, 2
8000305a:	7d016073          	csrsi	0x7d0,2

8000305e <start>:
        //
        // In a real embedded application ("Free-standing environment"),
        // main() does not get any arguments,
        // which means it is not necessary to init a0 and a1.
        //
        call    APP_ENTRY_POINT
8000305e:	0c0040ef          	jal	8000711e <reset_handler>
        tail    exit
80003062:	a009                	j	80003064 <exit>

80003064 <exit>:
MARK_FUNC exit
        //
        // In a free-standing environment, if returned from application:
        // Loop forever.
        //
        j       .
80003064:	a001                	j	80003064 <exit>
        la      a1, args
        call    debug_getargs
        li      a0, ARGSSPACE
        la      a1, args
#else
        li      a0, 0
80003066:	4501                	li	a0,0
        li      a1, 0
80003068:	4581                	li	a1,0
#endif

        call    APP_ENTRY_POINT
8000306a:	0b4040ef          	jal	8000711e <reset_handler>
        tail    exit
8000306e:	bfdd                	j	80003064 <exit>

Disassembly of section .text.core_local_mem_to_sys_address:

800034ee <core_local_mem_to_sys_address>:
#define HPM_CORE0 (0U)
#define HPM_CORE1 (1U)

/* map core local memory(DLM/ILM) to system address */
static inline uint32_t core_local_mem_to_sys_address(uint8_t core_id, uint32_t addr)
{
800034ee:	1141                	addi	sp,sp,-16
800034f0:	87aa                	mv	a5,a0
800034f2:	c42e                	sw	a1,8(sp)
800034f4:	00f107a3          	sb	a5,15(sp)
    (void) core_id;
    return addr;
800034f8:	47a2                	lw	a5,8(sp)
}
800034fa:	853e                	mv	a0,a5
800034fc:	0141                	addi	sp,sp,16
800034fe:	8082                	ret

Disassembly of section .text.trgm_output_config:

80003a00 <trgm_output_config>:
 * @param[in] ptr TRGM base address
 * @param[in] output Target output
 * @param[in] config Pointer to output configuration
 */
static inline void trgm_output_config(TRGM_Type *ptr, uint8_t output, trgm_output_t *config)
{
80003a00:	1141                	addi	sp,sp,-16
80003a02:	c62a                	sw	a0,12(sp)
80003a04:	87ae                	mv	a5,a1
80003a06:	c232                	sw	a2,4(sp)
80003a08:	00f105a3          	sb	a5,11(sp)
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003a0c:	4792                	lw	a5,4(sp)
80003a0e:	0087c783          	lbu	a5,8(a5)
80003a12:	86be                	mv	a3,a5
                        | (config->type & TRGM_TRGOCFG_FEDG2PEN_MASK)
80003a14:	4792                	lw	a5,4(sp)
80003a16:	43d8                	lw	a4,4(a5)
80003a18:	000207b7          	lui	a5,0x20
80003a1c:	8ff9                	and	a5,a5,a4
80003a1e:	00f6e733          	or	a4,a3,a5
                        | (config->type & TRGM_TRGOCFG_REDG2PEN_MASK)
80003a22:	4792                	lw	a5,4(sp)
80003a24:	43d4                	lw	a3,4(a5)
80003a26:	67c1                	lui	a5,0x10
80003a28:	8ff5                	and	a5,a5,a3
80003a2a:	00f766b3          	or	a3,a4,a5
                        | TRGM_TRGOCFG_OUTINV_SET(config->invert);
80003a2e:	4792                	lw	a5,4(sp)
80003a30:	0007c783          	lbu	a5,0(a5) # 10000 <__AHB_SRAM_segment_size__+0x8000>
80003a34:	01279713          	slli	a4,a5,0x12
80003a38:	000407b7          	lui	a5,0x40
80003a3c:	8f7d                	and	a4,a4,a5
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003a3e:	00b14783          	lbu	a5,11(sp)
                        | TRGM_TRGOCFG_OUTINV_SET(config->invert);
80003a42:	8f55                	or	a4,a4,a3
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003a44:	46b2                	lw	a3,12(sp)
80003a46:	40078793          	addi	a5,a5,1024 # 40400 <__DLM_segment_size__+0x400>
80003a4a:	078a                	slli	a5,a5,0x2
80003a4c:	97b6                	add	a5,a5,a3
80003a4e:	c398                	sw	a4,0(a5)
}
80003a50:	0001                	nop
80003a52:	0141                	addi	sp,sp,16
80003a54:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_unlock:

80003a56 <pwmv2_shadow_register_unlock>:
 * @brief unlock all shadow register
 *
 * @param[in] pwm_x PWM base address, HPM_PWMx(x=0..n)
 */
static inline void pwmv2_shadow_register_unlock(PWMV2_Type *pwm_x)
{
80003a56:	1141                	addi	sp,sp,-16
80003a58:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL0 = PWM_UNLOCK_KEY;
80003a5a:	47b2                	lw	a5,12(sp)
80003a5c:	b0382737          	lui	a4,0xb0382
80003a60:	60770713          	addi	a4,a4,1543 # b0382607 <__FLASH_segment_end__+0x2f382607>
80003a64:	c398                	sw	a4,0(a5)
}
80003a66:	0001                	nop
80003a68:	0141                	addi	sp,sp,16
80003a6a:	8082                	ret

Disassembly of section .text.pwmv2_set_trigout_cmp_index:

80003a6c <pwmv2_set_trigout_cmp_index>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param trigmux_chn @ref pwm_channel_t
 * @param cmp_index cmp index
 */
static inline void pwmv2_set_trigout_cmp_index(PWMV2_Type *pwm_x, pwm_channel_t trigmux_chn, uint8_t cmp_index)
{
80003a6c:	1141                	addi	sp,sp,-16
80003a6e:	c62a                	sw	a0,12(sp)
80003a70:	87ae                	mv	a5,a1
80003a72:	8732                	mv	a4,a2
80003a74:	00f105a3          	sb	a5,11(sp)
80003a78:	87ba                	mv	a5,a4
80003a7a:	00f10523          	sb	a5,10(sp)
    pwm_x->TRIGGER_CFG[trigmux_chn] = (pwm_x->TRIGGER_CFG[trigmux_chn] & ~PWMV2_TRIGGER_CFG_TRIGGER_OUT_SEL_MASK) | PWMV2_TRIGGER_CFG_TRIGGER_OUT_SEL_SET(cmp_index);
80003a7e:	00b14783          	lbu	a5,11(sp)
80003a82:	4732                	lw	a4,12(sp)
80003a84:	06078793          	addi	a5,a5,96
80003a88:	078a                	slli	a5,a5,0x2
80003a8a:	97ba                	add	a5,a5,a4
80003a8c:	439c                	lw	a5,0(a5)
80003a8e:	fe07f693          	andi	a3,a5,-32
80003a92:	00a14783          	lbu	a5,10(sp)
80003a96:	01f7f713          	andi	a4,a5,31
80003a9a:	00b14783          	lbu	a5,11(sp)
80003a9e:	8f55                	or	a4,a4,a3
80003aa0:	46b2                	lw	a3,12(sp)
80003aa2:	06078793          	addi	a5,a5,96
80003aa6:	078a                	slli	a5,a5,0x2
80003aa8:	97b6                	add	a5,a5,a3
80003aaa:	c398                	sw	a4,0(a5)
}
80003aac:	0001                	nop
80003aae:	0141                	addi	sp,sp,16
80003ab0:	8082                	ret

Disassembly of section .text.pwmv2_disable_software_force:

80003ab2 <pwmv2_disable_software_force>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param chn @ref pwm_channel_t
 */
static inline void pwmv2_disable_software_force(PWMV2_Type *pwm_x, pwm_channel_t chn)
{
80003ab2:	1141                	addi	sp,sp,-16
80003ab4:	c62a                	sw	a0,12(sp)
80003ab6:	87ae                	mv	a5,a1
80003ab8:	00f105a3          	sb	a5,11(sp)
    pwm_x->GLB_CTRL &= ~(PWMV2_GLB_CTRL_SW_FORCE_SET((1 << chn)));
80003abc:	47b2                	lw	a5,12(sp)
80003abe:	1f07a703          	lw	a4,496(a5)
80003ac2:	00b14783          	lbu	a5,11(sp)
80003ac6:	4685                	li	a3,1
80003ac8:	00f697b3          	sll	a5,a3,a5
80003acc:	01079693          	slli	a3,a5,0x10
80003ad0:	00ff07b7          	lui	a5,0xff0
80003ad4:	8ff5                	and	a5,a5,a3
80003ad6:	fff7c793          	not	a5,a5
80003ada:	8f7d                	and	a4,a4,a5
80003adc:	47b2                	lw	a5,12(sp)
80003ade:	1ee7a823          	sw	a4,496(a5) # ff01f0 <__DLM_segment_end__+0xdb01f0>
}
80003ae2:	0001                	nop
80003ae4:	0141                	addi	sp,sp,16
80003ae6:	8082                	ret

Disassembly of section .text.pwmv2_counter_select_data_offset_from_shadow_value:

80003ae8 <pwmv2_counter_select_data_offset_from_shadow_value>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 * @param index shadow index
 */
static inline void pwmv2_counter_select_data_offset_from_shadow_value(PWMV2_Type *pwm_x, pwm_counter_t counter, uint8_t index)
{
80003ae8:	1141                	addi	sp,sp,-16
80003aea:	c62a                	sw	a0,12(sp)
80003aec:	87ae                	mv	a5,a1
80003aee:	8732                	mv	a4,a2
80003af0:	00f105a3          	sb	a5,11(sp)
80003af4:	87ba                	mv	a5,a4
80003af6:	00f10523          	sb	a5,10(sp)
    pwm_x->CNT[counter].CFG1 = (pwm_x->CNT[counter].CFG1 & ~PWMV2_CNT_CFG1_CNT_IN_OFF_MASK) | PWMV2_CNT_CFG1_CNT_IN_OFF_SET(index);
80003afa:	00b14783          	lbu	a5,11(sp)
80003afe:	4732                	lw	a4,12(sp)
80003b00:	05078793          	addi	a5,a5,80
80003b04:	0792                	slli	a5,a5,0x4
80003b06:	97ba                	add	a5,a5,a4
80003b08:	43dc                	lw	a5,4(a5)
80003b0a:	fe07f693          	andi	a3,a5,-32
80003b0e:	00a14783          	lbu	a5,10(sp)
80003b12:	01f7f713          	andi	a4,a5,31
80003b16:	00b14783          	lbu	a5,11(sp)
80003b1a:	8f55                	or	a4,a4,a3
80003b1c:	46b2                	lw	a3,12(sp)
80003b1e:	05078793          	addi	a5,a5,80
80003b22:	0792                	slli	a5,a5,0x4
80003b24:	97b6                	add	a5,a5,a3
80003b26:	c3d8                	sw	a4,4(a5)
}
80003b28:	0001                	nop
80003b2a:	0141                	addi	sp,sp,16
80003b2c:	8082                	ret

Disassembly of section .text.pwmv2_counter_burst_disable:

80003b2e <pwmv2_counter_burst_disable>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 */
static inline void pwmv2_counter_burst_disable(PWMV2_Type *pwm_x, pwm_counter_t counter)
{
80003b2e:	1141                	addi	sp,sp,-16
80003b30:	c62a                	sw	a0,12(sp)
80003b32:	87ae                	mv	a5,a1
80003b34:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT[counter].CFG3 |= PWMV2_CNT_CFG3_CNT_BURST_MASK;
80003b38:	00b14783          	lbu	a5,11(sp)
80003b3c:	4732                	lw	a4,12(sp)
80003b3e:	05078793          	addi	a5,a5,80
80003b42:	0792                	slli	a5,a5,0x4
80003b44:	97ba                	add	a5,a5,a4
80003b46:	47d4                	lw	a3,12(a5)
80003b48:	00b14783          	lbu	a5,11(sp)
80003b4c:	6741                	lui	a4,0x10
80003b4e:	177d                	addi	a4,a4,-1 # ffff <__AHB_SRAM_segment_size__+0x7fff>
80003b50:	8f55                	or	a4,a4,a3
80003b52:	46b2                	lw	a3,12(sp)
80003b54:	05078793          	addi	a5,a5,80
80003b58:	0792                	slli	a5,a5,0x4
80003b5a:	97b6                	add	a5,a5,a3
80003b5c:	c7d8                	sw	a4,12(a5)
}
80003b5e:	0001                	nop
80003b60:	0141                	addi	sp,sp,16
80003b62:	8082                	ret

Disassembly of section .text.pwmv2_disable_counter:

80003b64 <pwmv2_disable_counter>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 */
static inline void pwmv2_disable_counter(PWMV2_Type *pwm_x, pwm_counter_t counter)
{
80003b64:	1141                	addi	sp,sp,-16
80003b66:	c62a                	sw	a0,12(sp)
80003b68:	87ae                	mv	a5,a1
80003b6a:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG &= ~PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET((1 << counter));
80003b6e:	47b2                	lw	a5,12(sp)
80003b70:	5407a703          	lw	a4,1344(a5)
80003b74:	00b14783          	lbu	a5,11(sp)
80003b78:	4685                	li	a3,1
80003b7a:	00f697b3          	sll	a5,a3,a5
80003b7e:	8bbd                	andi	a5,a5,15
80003b80:	fff7c793          	not	a5,a5
80003b84:	8f7d                	and	a4,a4,a5
80003b86:	47b2                	lw	a5,12(sp)
80003b88:	54e7a023          	sw	a4,1344(a5)
}
80003b8c:	0001                	nop
80003b8e:	0141                	addi	sp,sp,16
80003b90:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_source:

80003b92 <pwmv2_select_cmp_source>:
 * @param cmp_index cmp index
 * @param cmp_sel @ref pwm_cmp_source_t
 * @param index source index
 */
static inline void pwmv2_select_cmp_source(PWMV2_Type *pwm_x, uint8_t cmp_index, pwm_cmp_source_t cmp_sel, uint8_t index)
{
80003b92:	1141                	addi	sp,sp,-16
80003b94:	c62a                	sw	a0,12(sp)
80003b96:	87ae                	mv	a5,a1
80003b98:	8736                	mv	a4,a3
80003b9a:	00f105a3          	sb	a5,11(sp)
80003b9e:	87b2                	mv	a5,a2
80003ba0:	00f10523          	sb	a5,10(sp)
80003ba4:	87ba                	mv	a5,a4
80003ba6:	00f104a3          	sb	a5,9(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_IN_SEL_MASK) | PWMV2_CMP_CFG_CMP_IN_SEL_SET((cmp_sel + index));
80003baa:	00b14783          	lbu	a5,11(sp)
80003bae:	4732                	lw	a4,12(sp)
80003bb0:	08078793          	addi	a5,a5,128
80003bb4:	0792                	slli	a5,a5,0x4
80003bb6:	97ba                	add	a5,a5,a4
80003bb8:	4398                	lw	a4,0(a5)
80003bba:	ffc107b7          	lui	a5,0xffc10
80003bbe:	17fd                	addi	a5,a5,-1 # ffc0ffff <__AHB_SRAM_segment_end__+0xfa07fff>
80003bc0:	00f776b3          	and	a3,a4,a5
80003bc4:	00a14703          	lbu	a4,10(sp)
80003bc8:	00914783          	lbu	a5,9(sp)
80003bcc:	97ba                	add	a5,a5,a4
80003bce:	01079713          	slli	a4,a5,0x10
80003bd2:	003f07b7          	lui	a5,0x3f0
80003bd6:	8f7d                	and	a4,a4,a5
80003bd8:	00b14783          	lbu	a5,11(sp)
80003bdc:	8f55                	or	a4,a4,a3
80003bde:	46b2                	lw	a3,12(sp)
80003be0:	08078793          	addi	a5,a5,128 # 3f0080 <__DLM_segment_end__+0x1b0080>
80003be4:	0792                	slli	a5,a5,0x4
80003be6:	97b6                	add	a5,a5,a3
80003be8:	c398                	sw	a4,0(a5)
}
80003bea:	0001                	nop
80003bec:	0141                	addi	sp,sp,16
80003bee:	8082                	ret

Disassembly of section .text.pwmv2_cmp_select_counter:

80003bf0 <pwmv2_cmp_select_counter>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param cmp_index cmp index
 * @param counter_index @ref pwm_counter_t
 */
static inline void pwmv2_cmp_select_counter(PWMV2_Type *pwm_x, uint8_t cmp_index, pwm_counter_t counter_index)
{
80003bf0:	1141                	addi	sp,sp,-16
80003bf2:	c62a                	sw	a0,12(sp)
80003bf4:	87ae                	mv	a5,a1
80003bf6:	8732                	mv	a4,a2
80003bf8:	00f105a3          	sb	a5,11(sp)
80003bfc:	87ba                	mv	a5,a4
80003bfe:	00f10523          	sb	a5,10(sp)
    if (cmp_index >= 16) {
80003c02:	00b14703          	lbu	a4,11(sp)
80003c06:	47bd                	li	a5,15
80003c08:	02e7fc63          	bgeu	a5,a4,80003c40 <.L21>
        pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_CNT_MASK) | PWMV2_CMP_CFG_CMP_CNT_SET((counter_index));
80003c0c:	00b14783          	lbu	a5,11(sp)
80003c10:	4732                	lw	a4,12(sp)
80003c12:	08078793          	addi	a5,a5,128
80003c16:	0792                	slli	a5,a5,0x4
80003c18:	97ba                	add	a5,a5,a4
80003c1a:	4398                	lw	a4,0(a5)
80003c1c:	77d1                	lui	a5,0xffff4
80003c1e:	17fd                	addi	a5,a5,-1 # ffff3fff <__AHB_SRAM_segment_end__+0xfdebfff>
80003c20:	00f776b3          	and	a3,a4,a5
80003c24:	00a14783          	lbu	a5,10(sp)
80003c28:	07ba                	slli	a5,a5,0xe
80003c2a:	0807c733          	zext.h	a4,a5
80003c2e:	00b14783          	lbu	a5,11(sp)
80003c32:	8f55                	or	a4,a4,a3
80003c34:	46b2                	lw	a3,12(sp)
80003c36:	08078793          	addi	a5,a5,128
80003c3a:	0792                	slli	a5,a5,0x4
80003c3c:	97b6                	add	a5,a5,a3
80003c3e:	c398                	sw	a4,0(a5)

80003c40 <.L21>:
    }
}
80003c40:	0001                	nop
80003c42:	0141                	addi	sp,sp,16
80003c44:	8082                	ret

Disassembly of section .text.adc16_init_pmt_dma:

80003c46 <adc16_init_pmt_dma>:
 *
 * @param[in] ptr An ADC16 peripheral base address.
 * @param[in] addr A start address of DMA write operation.
 */
static inline void adc16_init_pmt_dma(ADC16_Type *ptr, uint32_t addr)
{
80003c46:	1141                	addi	sp,sp,-16
80003c48:	c62a                	sw	a0,12(sp)
80003c4a:	c42e                	sw	a1,8(sp)
    ptr->TRG_DMA_ADDR = addr & ADC16_TRG_DMA_ADDR_TRG_DMA_ADDR_MASK;
80003c4c:	47a2                	lw	a5,8(sp)
80003c4e:	ffc7f713          	andi	a4,a5,-4
80003c52:	47b2                	lw	a5,12(sp)
80003c54:	db98                	sw	a4,48(a5)
}
80003c56:	0001                	nop
80003c58:	0141                	addi	sp,sp,16
80003c5a:	8082                	ret

Disassembly of section .text.init_trigger_mux:

80003c5c <init_trigger_mux>:

/* =======================================================
 * 2. ADC 采样与触发矩阵初始化
 * ======================================================= */
void init_trigger_mux(TRGM_Type * ptr)
{
80003c5c:	7179                	addi	sp,sp,-48
80003c5e:	d606                	sw	ra,44(sp)
80003c60:	c62a                	sw	a0,12(sp)
    trgm_output_t trgm_output_cfg;
    trgm_output_cfg.invert = false;
80003c62:	00010a23          	sb	zero,20(sp)
    trgm_output_cfg.type   = trgm_output_same_as_input;
80003c66:	cc02                	sw	zero,24(sp)
    trgm_output_cfg.input  = BOARD_BLDC_PWM_TRG_ADC;
80003c68:	04800793          	li	a5,72
80003c6c:	00f10e23          	sb	a5,28(sp)
    trgm_output_config(ptr, BOARD_BLDC_TRG_ADC, &trgm_output_cfg);
80003c70:	085c                	addi	a5,sp,20
80003c72:	863e                	mv	a2,a5
80003c74:	03400593          	li	a1,52
80003c78:	4532                	lw	a0,12(sp)
80003c7a:	3359                	jal	80003a00 <trgm_output_config>
}
80003c7c:	0001                	nop
80003c7e:	50b2                	lw	ra,44(sp)
80003c80:	6145                	addi	sp,sp,48
80003c82:	8082                	ret

Disassembly of section .text.init_trigger_cfg:

80003c84 <init_trigger_cfg>:

void init_trigger_cfg(uint8_t trig_ch, bool inten)
{
80003c84:	7139                	addi	sp,sp,-64
80003c86:	de06                	sw	ra,60(sp)
80003c88:	87aa                	mv	a5,a0
80003c8a:	872e                	mv	a4,a1
80003c8c:	00f107a3          	sb	a5,15(sp)
80003c90:	87ba                	mv	a5,a4
80003c92:	00f10723          	sb	a5,14(sp)
    adc_pmt_config_t pmt_cfg;
    pmt_cfg.module = BOARD_BLDC_ADC_MODULE;
80003c96:	4789                	li	a5,2
80003c98:	00f10e23          	sb	a5,28(sp)
    pmt_cfg.config.adc12.trig_len  = BOARD_BLDC_ADC_PREEMPT_TRIG_LEN;
    pmt_cfg.config.adc12.inten[0] = inten;
    pmt_cfg.config.adc12.adc_ch[0] = BOARD_BLDC_ADC_CH_V;
    pmt_cfg.adc_base.adc12 = BOARD_BLDC_ADC_V_BASE;
#else
    pmt_cfg.config.adc16.trig_ch   = trig_ch;
80003c9c:	00f14783          	lbu	a5,15(sp)
80003ca0:	02f10623          	sb	a5,44(sp)
    pmt_cfg.config.adc16.trig_len  = BOARD_BLDC_ADC_PREEMPT_TRIG_LEN;
80003ca4:	4785                	li	a5,1
80003ca6:	02f106a3          	sb	a5,45(sp)
    pmt_cfg.config.adc16.inten[0] = inten;
80003caa:	00e14783          	lbu	a5,14(sp)
80003cae:	02f10223          	sb	a5,36(sp)
    pmt_cfg.config.adc16.adc_ch[0] = BOARD_BLDC_ADC_CH_V;
80003cb2:	47a9                	li	a5,10
80003cb4:	02f10423          	sb	a5,40(sp)
    pmt_cfg.adc_base.adc16 = BOARD_BLDC_ADC_V_BASE;
80003cb8:	f01047b7          	lui	a5,0xf0104
80003cbc:	d03e                	sw	a5,32(sp)
#endif
    hpm_adc_set_preempt_config(&pmt_cfg);
80003cbe:	087c                	addi	a5,sp,28
80003cc0:	853e                	mv	a0,a5
80003cc2:	188030ef          	jal	80006e4a <hpm_adc_set_preempt_config>

#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC12
    pmt_cfg.config.adc12.adc_ch[0] = BOARD_BLDC_ADC_CH_U;
    pmt_cfg.adc_base.adc12 = BOARD_BLDC_ADC_U_BASE;
#else
    pmt_cfg.config.adc16.adc_ch[0] = BOARD_BLDC_ADC_CH_U;
80003cc6:	47b9                	li	a5,14
80003cc8:	02f10423          	sb	a5,40(sp)
    pmt_cfg.adc_base.adc16 = BOARD_BLDC_ADC_U_BASE;
80003ccc:	f01007b7          	lui	a5,0xf0100
80003cd0:	d03e                	sw	a5,32(sp)
#endif
    hpm_adc_set_preempt_config(&pmt_cfg);
80003cd2:	087c                	addi	a5,sp,28
80003cd4:	853e                	mv	a0,a5
80003cd6:	174030ef          	jal	80006e4a <hpm_adc_set_preempt_config>
}
80003cda:	0001                	nop
80003cdc:	50f2                	lw	ra,60(sp)
80003cde:	6121                	addi	sp,sp,64
80003ce0:	8082                	ret

Disassembly of section .text.adc_init:

80003ce2 <adc_init>:

void adc_init(void)
{
80003ce2:	7139                	addi	sp,sp,-64
80003ce4:	de06                	sw	ra,60(sp)
    adc_config_t cfg;
    adc_channel_config_t ch_cfg;
    cfg.module = BOARD_BLDC_ADC_MODULE;
80003ce6:	4789                	li	a5,2
80003ce8:	00f10e23          	sb	a5,28(sp)
    hpm_adc_init_default_config(&cfg);
80003cec:	087c                	addi	a5,sp,28
80003cee:	853e                	mv	a0,a5
80003cf0:	07a030ef          	jal	80006d6a <hpm_adc_init_default_config>
    cfg.adc_base.adc12 = BOARD_BLDC_ADC_U_BASE;
    hpm_adc_init(&cfg);
    cfg.adc_base.adc12 = BOARD_BLDC_ADC_V_BASE;
    hpm_adc_init(&cfg);
#else
    board_init_adc_clock(BOARD_BLDC_ADC_U_BASE, true);
80003cf4:	4585                	li	a1,1
80003cf6:	f0100537          	lui	a0,0xf0100
80003cfa:	4c5000ef          	jal	800049be <board_init_adc_clock>
    board_init_adc_clock(BOARD_BLDC_ADC_V_BASE, true);
80003cfe:	4585                	li	a1,1
80003d00:	f0104537          	lui	a0,0xf0104
80003d04:	4bb000ef          	jal	800049be <board_init_adc_clock>
    cfg.config.adc16.res            = adc16_res_16_bits;
80003d08:	47d5                	li	a5,21
80003d0a:	02f10223          	sb	a5,36(sp)
    cfg.config.adc16.conv_mode      = adc16_conv_mode_preemption;
80003d0e:	478d                	li	a5,3
80003d10:	02f102a3          	sb	a5,37(sp)
    cfg.config.adc16.adc_clk_div    = adc16_clock_divider_4;
80003d14:	4791                	li	a5,4
80003d16:	d43e                	sw	a5,40(sp)
    cfg.config.adc16.sel_sync_ahb   = false;
80003d18:	02010723          	sb	zero,46(sp)
    cfg.config.adc16.adc_ahb_en = true;
80003d1c:	4785                	li	a5,1
80003d1e:	02f107a3          	sb	a5,47(sp)

    cfg.adc_base.adc16 = BOARD_BLDC_ADC_U_BASE;
80003d22:	f01007b7          	lui	a5,0xf0100
80003d26:	d03e                	sw	a5,32(sp)
    hpm_adc_init(&cfg);
80003d28:	087c                	addi	a5,sp,28
80003d2a:	853e                	mv	a0,a5
80003d2c:	09e030ef          	jal	80006dca <hpm_adc_init>
    cfg.adc_base.adc16 = BOARD_BLDC_ADC_V_BASE;
80003d30:	f01047b7          	lui	a5,0xf0104
80003d34:	d03e                	sw	a5,32(sp)
    hpm_adc_init(&cfg);
80003d36:	087c                	addi	a5,sp,28
80003d38:	853e                	mv	a0,a5
80003d3a:	090030ef          	jal	80006dca <hpm_adc_init>
#endif

    ch_cfg.module = BOARD_BLDC_ADC_MODULE;
80003d3e:	4789                	li	a5,2
80003d40:	00f10423          	sb	a5,8(sp)
    hpm_adc_init_channel_default_config(&ch_cfg);
80003d44:	003c                	addi	a5,sp,8
80003d46:	853e                	mv	a0,a5
80003d48:	052030ef          	jal	80006d9a <hpm_adc_init_channel_default_config>
    hpm_adc_channel_init(&ch_cfg);
    ch_cfg.adc_base.adc12                = BOARD_BLDC_ADC_V_BASE;
    ch_cfg.config.adc12_ch.ch            = BOARD_BLDC_ADC_CH_V;
    hpm_adc_channel_init(&ch_cfg);
#else
    ch_cfg.config.adc16_ch.sample_cycle  = 20;
80003d4c:	47d1                	li	a5,20
80003d4e:	cc3e                	sw	a5,24(sp)
    ch_cfg.adc_base.adc16                = BOARD_BLDC_ADC_U_BASE;
80003d50:	f01007b7          	lui	a5,0xf0100
80003d54:	c63e                	sw	a5,12(sp)
    ch_cfg.config.adc16_ch.ch            = BOARD_BLDC_ADC_CH_U;
80003d56:	47b9                	li	a5,14
80003d58:	00f10823          	sb	a5,16(sp)
    hpm_adc_channel_init(&ch_cfg);
80003d5c:	003c                	addi	a5,sp,8
80003d5e:	853e                	mv	a0,a5
80003d60:	0aa030ef          	jal	80006e0a <hpm_adc_channel_init>
    ch_cfg.adc_base.adc16                = BOARD_BLDC_ADC_V_BASE;
80003d64:	f01047b7          	lui	a5,0xf0104
80003d68:	c63e                	sw	a5,12(sp)
    ch_cfg.config.adc16_ch.ch            = BOARD_BLDC_ADC_CH_V;
80003d6a:	47a9                	li	a5,10
80003d6c:	00f10823          	sb	a5,16(sp)
    hpm_adc_channel_init(&ch_cfg);
80003d70:	003c                	addi	a5,sp,8
80003d72:	853e                	mv	a0,a5
80003d74:	096030ef          	jal	80006e0a <hpm_adc_channel_init>
#endif

    init_trigger_mux(BOARD_BLDCPWM_TRGM);
80003d78:	f047c537          	lui	a0,0xf047c
80003d7c:	35c5                	jal	80003c5c <init_trigger_mux>
    init_trigger_cfg(BOARD_BLDC_ADC_TRG, false); // 关闭中断，依靠 DMA
80003d7e:	4581                	li	a1,0
80003d80:	4501                	li	a0,0
80003d82:	3709                	jal	80003c84 <init_trigger_cfg>

#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC16
    adc16_enable_pmt_queue(BOARD_BLDC_ADC_U_BASE, BOARD_BLDC_ADC_TRG);
80003d84:	4581                	li	a1,0
80003d86:	f0100537          	lui	a0,0xf0100
80003d8a:	78f040ef          	jal	80008d18 <adc16_enable_pmt_queue>
    adc16_enable_pmt_queue(BOARD_BLDC_ADC_V_BASE, BOARD_BLDC_ADC_TRG);
80003d8e:	4581                	li	a1,0
80003d90:	f0104537          	lui	a0,0xf0104
80003d94:	785040ef          	jal	80008d18 <adc16_enable_pmt_queue>
#endif

    hpm_adc_init_pmt_dma(&hpm_adc_u, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)adc_buff[ADCU_INDEX]));
80003d98:	002007b7          	lui	a5,0x200
80003d9c:	00078793          	mv	a5,a5
80003da0:	85be                	mv	a1,a5
80003da2:	4501                	li	a0,0
80003da4:	f4aff0ef          	jal	800034ee <core_local_mem_to_sys_address>
80003da8:	87aa                	mv	a5,a0
80003daa:	85be                	mv	a1,a5
80003dac:	012007b7          	lui	a5,0x1200
80003db0:	04078513          	addi	a0,a5,64 # 1200040 <hpm_adc_u>
80003db4:	0d6030ef          	jal	80006e8a <hpm_adc_init_pmt_dma>
    hpm_adc_init_pmt_dma(&hpm_adc_v, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)adc_buff[ADCV_INDEX]));
80003db8:	002007b7          	lui	a5,0x200
80003dbc:	0c078793          	addi	a5,a5,192 # 2000c0 <adc_buff+0xc0>
80003dc0:	85be                	mv	a1,a5
80003dc2:	4501                	li	a0,0
80003dc4:	f2aff0ef          	jal	800034ee <core_local_mem_to_sys_address>
80003dc8:	87aa                	mv	a5,a0
80003dca:	85be                	mv	a1,a5
80003dcc:	012007b7          	lui	a5,0x1200
80003dd0:	03878513          	addi	a0,a5,56 # 1200038 <hpm_adc_v>
80003dd4:	0b6030ef          	jal	80006e8a <hpm_adc_init_pmt_dma>
}
80003dd8:	0001                	nop
80003dda:	50f2                	lw	ra,60(sp)
80003ddc:	6121                	addi	sp,sp,64
80003dde:	8082                	ret

Disassembly of section .text.motor_adc_midpoint:

80003de0 <motor_adc_midpoint>:

// 采集 ADC 零点偏移量
void motor_adc_midpoint(void)
{
80003de0:	1101                	addi	sp,sp,-32
80003de2:	ce06                	sw	ra,28(sp)
    uint32_t adc_u_sum = 0;
80003de4:	c602                	sw	zero,12(sp)
    uint32_t adc_v_sum = 0;
80003de6:	c402                	sw	zero,8(sp)
    uint32_t times = 0;
80003de8:	c202                	sw	zero,4(sp)

    printf("Calibrating ADC Midpoint...\n");
80003dea:	87818513          	addi	a0,gp,-1928 # 80003110 <.LC1>
80003dee:	7b3010ef          	jal	80005da0 <printf>

80003df2 <.L53>:
    do {
        adc_u_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[0][BOARD_BLDC_ADC_TRG*4]);
80003df2:	002007b7          	lui	a5,0x200
80003df6:	00078793          	mv	a5,a5
80003dfa:	439c                	lw	a5,0(a5)
80003dfc:	0047d713          	srli	a4,a5,0x4
80003e00:	6785                	lui	a5,0x1
80003e02:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80003e04:	8ff9                	and	a5,a5,a4
80003e06:	4732                	lw	a4,12(sp)
80003e08:	97ba                	add	a5,a5,a4
80003e0a:	c63e                	sw	a5,12(sp)
        adc_v_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[1][BOARD_BLDC_ADC_TRG*4]);
80003e0c:	002007b7          	lui	a5,0x200
80003e10:	00078793          	mv	a5,a5
80003e14:	0c07a783          	lw	a5,192(a5) # 2000c0 <adc_buff+0xc0>
80003e18:	0047d713          	srli	a4,a5,0x4
80003e1c:	6785                	lui	a5,0x1
80003e1e:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80003e20:	8ff9                	and	a5,a5,a4
80003e22:	4722                	lw	a4,8(sp)
80003e24:	97ba                	add	a5,a5,a4
80003e26:	c43e                	sw	a5,8(sp)
        times++;
80003e28:	4792                	lw	a5,4(sp)
80003e2a:	0785                	addi	a5,a5,1
80003e2c:	c23e                	sw	a5,4(sp)
        board_delay_ms(1);
80003e2e:	4505                	li	a0,1
80003e30:	305030ef          	jal	80007934 <board_delay_ms>
        if (times >= CURRENT_SET_TIME_MS) {
80003e34:	4712                	lw	a4,4(sp)
80003e36:	0c700793          	li	a5,199
80003e3a:	00e7e363          	bltu	a5,a4,80003e40 <.L55>
        adc_u_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[0][BOARD_BLDC_ADC_TRG*4]);
80003e3e:	bf55                	j	80003df2 <.L53>

80003e40 <.L55>:
            break;
80003e40:	0001                	nop
        }
    } while (1);
    adc_u_midpoint = adc_u_sum / CURRENT_SET_TIME_MS;
80003e42:	4732                	lw	a4,12(sp)
80003e44:	51eb87b7          	lui	a5,0x51eb8
80003e48:	51f78793          	addi	a5,a5,1311 # 51eb851f <_extram_size+0x4feb851f>
80003e4c:	02f737b3          	mulhu	a5,a4,a5
80003e50:	0067d713          	srli	a4,a5,0x6
80003e54:	002007b7          	lui	a5,0x200
80003e58:	24e7a023          	sw	a4,576(a5) # 200240 <adc_u_midpoint>
    adc_v_midpoint = adc_v_sum / CURRENT_SET_TIME_MS;
80003e5c:	4722                	lw	a4,8(sp)
80003e5e:	51eb87b7          	lui	a5,0x51eb8
80003e62:	51f78793          	addi	a5,a5,1311 # 51eb851f <_extram_size+0x4feb851f>
80003e66:	02f737b3          	mulhu	a5,a4,a5
80003e6a:	0067d713          	srli	a4,a5,0x6
80003e6e:	002007b7          	lui	a5,0x200
80003e72:	24e7a223          	sw	a4,580(a5) # 200244 <adc_v_midpoint>
    printf("ADC Calibration Done: U_mid = %d, V_mid = %d\n", adc_u_midpoint, adc_v_midpoint);
80003e76:	002007b7          	lui	a5,0x200
80003e7a:	2407a703          	lw	a4,576(a5) # 200240 <adc_u_midpoint>
80003e7e:	002007b7          	lui	a5,0x200
80003e82:	2447a783          	lw	a5,580(a5) # 200244 <adc_v_midpoint>
80003e86:	863e                	mv	a2,a5
80003e88:	85ba                	mv	a1,a4
80003e8a:	89818513          	addi	a0,gp,-1896 # 80003130 <.LC2>
80003e8e:	713010ef          	jal	80005da0 <printf>
}
80003e92:	0001                	nop
80003e94:	40f2                	lw	ra,28(sp)
80003e96:	6105                	addi	sp,sp,32
80003e98:	8082                	ret

Disassembly of section .text.bdc_pwm_init:

80003e9a <bdc_pwm_init>:

/* =======================================================
 * 3. BDC PWM 初始化与占空比设置
 * ======================================================= */
void bdc_pwm_init(uint32_t freq_hz)
{
80003e9a:	7175                	addi	sp,sp,-144
80003e9c:	c706                	sw	ra,140(sp)
80003e9e:	c62a                	sw	a0,12(sp)
    uint32_t bus_freq = clock_get_frequency(MOTOR_PWM_CLOCK_NAME);
80003ea0:	015207b7          	lui	a5,0x1520
80003ea4:	40078513          	addi	a0,a5,1024 # 1520400 <__SHARE_RAM_segment_end__+0x220400>
80003ea8:	43c030ef          	jal	800072e4 <clock_get_frequency>
80003eac:	deaa                	sw	a0,124(sp)
    motor_reload = bus_freq / freq_hz - 1;
80003eae:	5776                	lw	a4,124(sp)
80003eb0:	47b2                	lw	a5,12(sp)
80003eb2:	02f757b3          	divu	a5,a4,a5
80003eb6:	fff78713          	addi	a4,a5,-1
80003eba:	012007b7          	lui	a5,0x1200
80003ebe:	00e7ae23          	sw	a4,28(a5) # 120001c <motor_reload>

    pwmv2_deinit(MOTOR_PWM);
80003ec2:	f0424537          	lui	a0,0xf0424
80003ec6:	38a040ef          	jal	80008250 <pwmv2_deinit>

    pwmv2_cmp_config_t cmp_cfg[2] = {0};
80003eca:	ca82                	sw	zero,84(sp)
80003ecc:	cc82                	sw	zero,88(sp)
80003ece:	ce82                	sw	zero,92(sp)
80003ed0:	d082                	sw	zero,96(sp)
80003ed2:	d282                	sw	zero,100(sp)
80003ed4:	d482                	sw	zero,104(sp)
80003ed6:	d682                	sw	zero,108(sp)
80003ed8:	d882                	sw	zero,112(sp)
    pwmv2_pair_config_t pwm_cfg = {0};
80003eda:	ce02                	sw	zero,28(sp)
80003edc:	d002                	sw	zero,32(sp)
80003ede:	d202                	sw	zero,36(sp)
80003ee0:	d402                	sw	zero,40(sp)
80003ee2:	d602                	sw	zero,44(sp)
80003ee4:	d802                	sw	zero,48(sp)
80003ee6:	da02                	sw	zero,52(sp)
80003ee8:	dc02                	sw	zero,56(sp)
80003eea:	de02                	sw	zero,60(sp)
80003eec:	c082                	sw	zero,64(sp)
80003eee:	c282                	sw	zero,68(sp)
80003ef0:	c482                	sw	zero,72(sp)
80003ef2:	c682                	sw	zero,76(sp)
80003ef4:	c882                	sw	zero,80(sp)

    // 配置比较器参数 (U相 和 V相)
    cmp_cfg[0].cmp = motor_reload; 
80003ef6:	012007b7          	lui	a5,0x1200
80003efa:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80003efe:	cabe                	sw	a5,84(sp)
    cmp_cfg[0].enable_half_cmp = false;
80003f00:	04010c23          	sb	zero,88(sp)
    cmp_cfg[0].enable_hrcmp = false;
80003f04:	04010ca3          	sb	zero,89(sp)
    cmp_cfg[0].cmp_source = cmp_value_from_shadow_val;
80003f08:	04010d23          	sb	zero,90(sp)
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(1);
80003f0c:	4785                	li	a5,1
80003f0e:	04f10e23          	sb	a5,92(sp)
    cmp_cfg[0].update_trigger = pwm_shadow_register_update_on_reload;
80003f12:	4789                	li	a5,2
80003f14:	04f10f23          	sb	a5,94(sp)
    
    cmp_cfg[1].cmp = motor_reload;
80003f18:	012007b7          	lui	a5,0x1200
80003f1c:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80003f20:	d2be                	sw	a5,100(sp)
    cmp_cfg[1].enable_half_cmp = false;
80003f22:	06010423          	sb	zero,104(sp)
    cmp_cfg[1].enable_hrcmp = false;
80003f26:	060104a3          	sb	zero,105(sp)
    cmp_cfg[1].cmp_source = cmp_value_from_shadow_val;
80003f2a:	06010523          	sb	zero,106(sp)
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(2);
80003f2e:	4789                	li	a5,2
80003f30:	06f10623          	sb	a5,108(sp)
    cmp_cfg[1].update_trigger = pwm_shadow_register_update_on_reload;
80003f34:	4789                	li	a5,2
80003f36:	06f10723          	sb	a5,110(sp)

    pwmv2_get_default_config(&pwm_cfg.pwm[0]);
80003f3a:	087c                	addi	a5,sp,28
80003f3c:	853e                	mv	a0,a5
80003f3e:	4ad020ef          	jal	80006bea <pwmv2_get_default_config>
    pwmv2_get_default_config(&pwm_cfg.pwm[1]);
80003f42:	087c                	addi	a5,sp,28
80003f44:	07f1                	addi	a5,a5,28
80003f46:	853e                	mv	a0,a5
80003f48:	4a3020ef          	jal	80006bea <pwmv2_get_default_config>
    
    pwm_cfg.pwm[0].enable_output = true;
80003f4c:	4785                	li	a5,1
80003f4e:	00f10e23          	sb	a5,28(sp)
    pwm_cfg.pwm[0].update_trigger = pwm_reload_update_on_reload;
80003f52:	4789                	li	a5,2
80003f54:	02f10323          	sb	a5,38(sp)
    pwm_cfg.pwm[0].dead_zone_in_half_cycle = 100; 
80003f58:	06400793          	li	a5,100
80003f5c:	d83e                	sw	a5,48(sp)
    
    pwm_cfg.pwm[1].enable_output = true;
80003f5e:	4785                	li	a5,1
80003f60:	02f10c23          	sb	a5,56(sp)
    pwm_cfg.pwm[1].update_trigger = pwm_reload_update_on_reload;
80003f64:	4789                	li	a5,2
80003f66:	04f10123          	sb	a5,66(sp)
    pwm_cfg.pwm[1].dead_zone_in_half_cycle = 100; 
80003f6a:	06400793          	li	a5,100
80003f6e:	c6be                	sw	a5,76(sp)

    pwmv2_disable_counter(MOTOR_PWM, pwm_counter_0);
80003f70:	4581                	li	a1,0
80003f72:	f0424537          	lui	a0,0xf0424
80003f76:	36fd                	jal	80003b64 <pwmv2_disable_counter>
    pwmv2_reset_counter(MOTOR_PWM, pwm_counter_0);
80003f78:	4581                	li	a1,0
80003f7a:	f0424537          	lui	a0,0xf0424
80003f7e:	5b9020ef          	jal	80006d36 <pwmv2_reset_counter>
    pwmv2_disable_counter(MOTOR_PWM, pwm_counter_1); 
80003f82:	4585                	li	a1,1
80003f84:	f0424537          	lui	a0,0xf0424
80003f88:	3ef1                	jal	80003b64 <pwmv2_disable_counter>
    pwmv2_reset_counter(MOTOR_PWM, pwm_counter_1);  
80003f8a:	4585                	li	a1,1
80003f8c:	f0424537          	lui	a0,0xf0424
80003f90:	5a7020ef          	jal	80006d36 <pwmv2_reset_counter>

    // 绑定 U 相 (Channel 0)
    pwmv2_setup_waveform_in_pair(MOTOR_PWM, pwm_channel_0, &pwm_cfg, PWMV2_CMP_INDEX(0), &cmp_cfg[0], 2);
80003f94:	08d8                	addi	a4,sp,84
80003f96:	0870                	addi	a2,sp,28
80003f98:	4789                	li	a5,2
80003f9a:	4681                	li	a3,0
80003f9c:	4581                	li	a1,0
80003f9e:	f0424537          	lui	a0,0xf0424
80003fa2:	4ec040ef          	jal	8000848e <pwmv2_setup_waveform_in_pair>
    
    // 绑定 V 相 (Channel 2)
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(3);
80003fa6:	478d                	li	a5,3
80003fa8:	04f10e23          	sb	a5,92(sp)
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(4);
80003fac:	4791                	li	a5,4
80003fae:	06f10623          	sb	a5,108(sp)
    pwmv2_setup_waveform_in_pair(MOTOR_PWM, pwm_channel_2, &pwm_cfg, PWMV2_CMP_INDEX(4), &cmp_cfg[0], 2);
80003fb2:	08d8                	addi	a4,sp,84
80003fb4:	0870                	addi	a2,sp,28
80003fb6:	4789                	li	a5,2
80003fb8:	4691                	li	a3,4
80003fba:	4589                	li	a1,2
80003fbc:	f0424537          	lui	a0,0xf0424
80003fc0:	4ce040ef          	jal	8000848e <pwmv2_setup_waveform_in_pair>

    // ==========================================
    // 硬件触发 ADC 采样 (绑定到 SHADOW 9)
    // ==========================================
    pwmv2_select_cmp_source(MOTOR_PWM, BOARD_BLDCPWM_CMP_TRIG_CMP, cmp_value_from_shadow_val, PWMV2_SHADOW_INDEX(9));
80003fc4:	46a5                	li	a3,9
80003fc6:	4601                	li	a2,0
80003fc8:	45c1                	li	a1,16
80003fca:	f0424537          	lui	a0,0xf0424
80003fce:	36d1                	jal	80003b92 <pwmv2_select_cmp_source>
    pwmv2_set_trigout_cmp_index(MOTOR_PWM, BOARD_BLDC_PWM_TRIG_OUT_CHN, BOARD_BLDCPWM_CMP_TRIG_CMP);
80003fd0:	4641                	li	a2,16
80003fd2:	4581                	li	a1,0
80003fd4:	f0424537          	lui	a0,0xf0424
80003fd8:	3c51                	jal	80003a6c <pwmv2_set_trigout_cmp_index>
    pwmv2_cmp_select_counter(MOTOR_PWM, BOARD_BLDCPWM_CMP_TRIG_CMP, pwm_counter_0);
80003fda:	4601                	li	a2,0
80003fdc:	45c1                	li	a1,16
80003fde:	f0424537          	lui	a0,0xf0424
80003fe2:	3139                	jal	80003bf0 <pwmv2_cmp_select_counter>

    pwmv2_shadow_register_unlock(MOTOR_PWM);
80003fe4:	f0424537          	lui	a0,0xf0424
80003fe8:	34bd                	jal	80003a56 <pwmv2_shadow_register_unlock>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(0), motor_reload, 0, false);
80003fea:	012007b7          	lui	a5,0x1200
80003fee:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80003ff2:	4701                	li	a4,0
80003ff4:	4681                	li	a3,0
80003ff6:	863e                	mv	a2,a5
80003ff8:	4581                	li	a1,0
80003ffa:	f0424537          	lui	a0,0xf0424
80003ffe:	4b1020ef          	jal	80006cae <pwmv2_set_shadow_val>
    
    // 【已修正】：默认占空比 0，上电瞬间死死拉低(下管导通)，绝不悬空！
    uint32_t turn_on_zero  = motor_reload + 1; 
80004002:	012007b7          	lui	a5,0x1200
80004006:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
8000400a:	0785                	addi	a5,a5,1
8000400c:	dcbe                	sw	a5,120(sp)
    uint32_t turn_off_zero = 0;
8000400e:	da82                	sw	zero,116(sp)
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), turn_on_zero, 0, false); 
80004010:	4701                	li	a4,0
80004012:	4681                	li	a3,0
80004014:	5666                	lw	a2,120(sp)
80004016:	4585                	li	a1,1
80004018:	f0424537          	lui	a0,0xf0424
8000401c:	493020ef          	jal	80006cae <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), turn_off_zero, 0, false); 
80004020:	4701                	li	a4,0
80004022:	4681                	li	a3,0
80004024:	5656                	lw	a2,116(sp)
80004026:	4589                	li	a1,2
80004028:	f0424537          	lui	a0,0xf0424
8000402c:	483020ef          	jal	80006cae <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(3), turn_on_zero, 0, false); 
80004030:	4701                	li	a4,0
80004032:	4681                	li	a3,0
80004034:	5666                	lw	a2,120(sp)
80004036:	458d                	li	a1,3
80004038:	f0424537          	lui	a0,0xf0424
8000403c:	473020ef          	jal	80006cae <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(4), turn_off_zero, 0, false); 
80004040:	4701                	li	a4,0
80004042:	4681                	li	a3,0
80004044:	5656                	lw	a2,116(sp)
80004046:	4591                	li	a1,4
80004048:	f0424537          	lui	a0,0xf0424
8000404c:	463020ef          	jal	80006cae <pwmv2_set_shadow_val>
    
    // 设置 ADC 触发时刻（设为 1，即 PWM 周期起点的瞬间采样，此时无开关噪声）
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(9), 1, 0, false);
80004050:	4701                	li	a4,0
80004052:	4681                	li	a3,0
80004054:	4605                	li	a2,1
80004056:	45a5                	li	a1,9
80004058:	f0424537          	lui	a0,0xf0424
8000405c:	453020ef          	jal	80006cae <pwmv2_set_shadow_val>

    pwmv2_shadow_register_lock(MOTOR_PWM);
80004060:	f0424537          	lui	a0,0xf0424
80004064:	3c7020ef          	jal	80006c2a <pwmv2_shadow_register_lock>

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR_PWM, pwm_counter_0, PWMV2_SHADOW_INDEX(0));
80004068:	4601                	li	a2,0
8000406a:	4581                	li	a1,0
8000406c:	f0424537          	lui	a0,0xf0424
80004070:	3ca5                	jal	80003ae8 <pwmv2_counter_select_data_offset_from_shadow_value>
    pwmv2_counter_burst_disable(MOTOR_PWM, pwm_counter_0);
80004072:	4581                	li	a1,0
80004074:	f0424537          	lui	a0,0xf0424
80004078:	3c5d                	jal	80003b2e <pwmv2_counter_burst_disable>
    pwmv2_set_reload_update_time(MOTOR_PWM, pwm_counter_0, pwm_reload_update_on_reload);
8000407a:	4609                	li	a2,2
8000407c:	4581                	li	a1,0
8000407e:	f0424537          	lui	a0,0xf0424
80004082:	46d020ef          	jal	80006cee <pwmv2_set_reload_update_time>

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR_PWM, pwm_counter_1, PWMV2_SHADOW_INDEX(0));
80004086:	4601                	li	a2,0
80004088:	4585                	li	a1,1
8000408a:	f0424537          	lui	a0,0xf0424
8000408e:	3ca9                	jal	80003ae8 <pwmv2_counter_select_data_offset_from_shadow_value>
    pwmv2_counter_burst_disable(MOTOR_PWM, pwm_counter_1);
80004090:	4585                	li	a1,1
80004092:	f0424537          	lui	a0,0xf0424
80004096:	3c61                	jal	80003b2e <pwmv2_counter_burst_disable>
    pwmv2_set_reload_update_time(MOTOR_PWM, pwm_counter_1, pwm_reload_update_on_reload);
80004098:	4609                	li	a2,2
8000409a:	4585                	li	a1,1
8000409c:	f0424537          	lui	a0,0xf0424
800040a0:	44f020ef          	jal	80006cee <pwmv2_set_reload_update_time>

    pwmv2_issue_shadow_register_lock_event(MOTOR_PWM);
800040a4:	f0424537          	lui	a0,0xf0424
800040a8:	36b020ef          	jal	80006c12 <pwmv2_issue_shadow_register_lock_event>
    
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_H);
800040ac:	4581                	li	a1,0
800040ae:	f0424537          	lui	a0,0xf0424
800040b2:	3401                	jal	80003ab2 <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_L);
800040b4:	4585                	li	a1,1
800040b6:	f0424537          	lui	a0,0xf0424
800040ba:	3ae5                	jal	80003ab2 <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_H);
800040bc:	4589                	li	a1,2
800040be:	f0424537          	lui	a0,0xf0424
800040c2:	3ac5                	jal	80003ab2 <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_L);
800040c4:	458d                	li	a1,3
800040c6:	f0424537          	lui	a0,0xf0424
800040ca:	32e5                	jal	80003ab2 <pwmv2_disable_software_force>

    // 同步启动 Counter 0 和 Counter 1
    pwmv2_enable_multi_counter_sync(MOTOR_PWM, 0x03);
800040cc:	458d                	li	a1,3
800040ce:	f0424537          	lui	a0,0xf0424
800040d2:	371020ef          	jal	80006c42 <pwmv2_enable_multi_counter_sync>
    pwmv2_start_pwm_output_sync(MOTOR_PWM, 0x03);
800040d6:	458d                	li	a1,3
800040d8:	f0424537          	lui	a0,0xf0424
800040dc:	3a7020ef          	jal	80006c82 <pwmv2_start_pwm_output_sync>
}
800040e0:	0001                	nop
800040e2:	40ba                	lw	ra,140(sp)
800040e4:	6149                	addi	sp,sp,144
800040e6:	8082                	ret

Disassembly of section .text._clean_up:

800040e8 <_clean_up>:
#define MAIN_ENTRY main
#endif
extern int MAIN_ENTRY(void);

__attribute__((weak)) void _clean_up(void)
{
800040e8:	7139                	addi	sp,sp,-64

800040ea <.LBB18>:
 * @brief   Disable IRQ from interrupt controller
 *
 */
ATTR_ALWAYS_INLINE static inline void disable_irq_from_intc(void)
{
    clear_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
800040ea:	28b01793          	bseti	a5,zero,0xb
800040ee:	3047b073          	csrc	mie,a5
}
800040f2:	0001                	nop
800040f4:	da02                	sw	zero,52(sp)
800040f6:	d802                	sw	zero,48(sp)
800040f8:	e40007b7          	lui	a5,0xe4000
800040fc:	d63e                	sw	a5,44(sp)
800040fe:	57d2                	lw	a5,52(sp)
80004100:	d43e                	sw	a5,40(sp)
80004102:	57c2                	lw	a5,48(sp)
80004104:	d23e                	sw	a5,36(sp)

80004106 <.LBB20>:
                                                           uint32_t target,
                                                           uint32_t threshold)
{
    volatile uint32_t *threshold_ptr = (volatile uint32_t *)(base +
            HPM_PLIC_THRESHOLD_OFFSET +
            (target << HPM_PLIC_THRESHOLD_SHIFT_PER_TARGET));
80004106:	57a2                	lw	a5,40(sp)
80004108:	00c79713          	slli	a4,a5,0xc
            HPM_PLIC_THRESHOLD_OFFSET +
8000410c:	57b2                	lw	a5,44(sp)
8000410e:	973e                	add	a4,a4,a5
80004110:	002007b7          	lui	a5,0x200
80004114:	97ba                	add	a5,a5,a4
    volatile uint32_t *threshold_ptr = (volatile uint32_t *)(base +
80004116:	d03e                	sw	a5,32(sp)
    *threshold_ptr = threshold;
80004118:	5782                	lw	a5,32(sp)
8000411a:	5712                	lw	a4,36(sp)
8000411c:	c398                	sw	a4,0(a5)
}
8000411e:	0001                	nop

80004120 <.LBE22>:
 * @param[in] threshold Threshold of IRQ can be serviced
 */
ATTR_ALWAYS_INLINE static inline void intc_set_threshold(uint32_t target, uint32_t threshold)
{
    __plic_set_threshold(HPM_PLIC_BASE, target, threshold);
}
80004120:	0001                	nop

80004122 <.LBB24>:
    /* clean up plic, it will help while debugging */
    disable_irq_from_intc();
    intc_m_set_threshold(0);
    for (uint32_t irq = 0; irq < 128; irq++) {
80004122:	de02                	sw	zero,60(sp)
80004124:	a82d                	j	8000415e <.L2>

80004126 <.L3>:
80004126:	ce02                	sw	zero,28(sp)
80004128:	57f2                	lw	a5,60(sp)
8000412a:	cc3e                	sw	a5,24(sp)
8000412c:	e40007b7          	lui	a5,0xe4000
80004130:	ca3e                	sw	a5,20(sp)
80004132:	47f2                	lw	a5,28(sp)
80004134:	c83e                	sw	a5,16(sp)
80004136:	47e2                	lw	a5,24(sp)
80004138:	c63e                	sw	a5,12(sp)

8000413a <.LBB25>:
                                                          uint32_t target,
                                                          uint32_t irq)
{
    volatile uint32_t *claim_addr = (volatile uint32_t *)(base +
            HPM_PLIC_CLAIM_OFFSET +
            (target << HPM_PLIC_CLAIM_SHIFT_PER_TARGET));
8000413a:	47c2                	lw	a5,16(sp)
8000413c:	00c79713          	slli	a4,a5,0xc
            HPM_PLIC_CLAIM_OFFSET +
80004140:	47d2                	lw	a5,20(sp)
80004142:	973e                	add	a4,a4,a5
80004144:	002007b7          	lui	a5,0x200
80004148:	0791                	addi	a5,a5,4 # 200004 <adc_buff+0x4>
8000414a:	97ba                	add	a5,a5,a4
    volatile uint32_t *claim_addr = (volatile uint32_t *)(base +
8000414c:	c43e                	sw	a5,8(sp)
    *claim_addr = irq;
8000414e:	47a2                	lw	a5,8(sp)
80004150:	4732                	lw	a4,12(sp)
80004152:	c398                	sw	a4,0(a5)
}
80004154:	0001                	nop

80004156 <.LBE27>:
 *
 */
ATTR_ALWAYS_INLINE static inline void intc_complete_irq(uint32_t target, uint32_t irq)
{
    __plic_complete_irq(HPM_PLIC_BASE, target, irq);
}
80004156:	0001                	nop

80004158 <.LBE25>:
80004158:	57f2                	lw	a5,60(sp)
8000415a:	0785                	addi	a5,a5,1
8000415c:	de3e                	sw	a5,60(sp)

8000415e <.L2>:
8000415e:	5772                	lw	a4,60(sp)
80004160:	07f00793          	li	a5,127
80004164:	fce7f1e3          	bgeu	a5,a4,80004126 <.L3>

80004168 <.LBB29>:
        intc_m_complete_irq(irq);
    }
    /* clear any bits left in plic enable register */
    for (uint32_t i = 0; i < 4; i++) {
80004168:	dc02                	sw	zero,56(sp)
8000416a:	a821                	j	80004182 <.L4>

8000416c <.L5>:
        *(volatile uint32_t *)(HPM_PLIC_BASE + HPM_PLIC_ENABLE_OFFSET + (i << 2)) = 0;
8000416c:	57e2                	lw	a5,56(sp)
8000416e:	00279713          	slli	a4,a5,0x2
80004172:	e40027b7          	lui	a5,0xe4002
80004176:	97ba                	add	a5,a5,a4
80004178:	0007a023          	sw	zero,0(a5) # e4002000 <__FLASH_segment_end__+0x63002000>
    for (uint32_t i = 0; i < 4; i++) {
8000417c:	57e2                	lw	a5,56(sp)
8000417e:	0785                	addi	a5,a5,1
80004180:	dc3e                	sw	a5,56(sp)

80004182 <.L4>:
80004182:	5762                	lw	a4,56(sp)
80004184:	478d                	li	a5,3
80004186:	fee7f3e3          	bgeu	a5,a4,8000416c <.L5>

8000418a <.LBE29>:
    }
}
8000418a:	0001                	nop
8000418c:	0001                	nop
8000418e:	6121                	addi	sp,sp,64
80004190:	8082                	ret

Disassembly of section .text.syscall_handler:

80004192 <syscall_handler>:
__attribute__((weak)) void swi_isr(void)
{
}

__attribute__((weak)) void syscall_handler(long n, long a0, long a1, long a2, long a3)
{
80004192:	1101                	addi	sp,sp,-32
80004194:	ce2a                	sw	a0,28(sp)
80004196:	cc2e                	sw	a1,24(sp)
80004198:	ca32                	sw	a2,20(sp)
8000419a:	c836                	sw	a3,16(sp)
8000419c:	c63a                	sw	a4,12(sp)
    (void) n;
    (void) a0;
    (void) a1;
    (void) a2;
    (void) a3;
}
8000419e:	0001                	nop
800041a0:	6105                	addi	sp,sp,32
800041a2:	8082                	ret

Disassembly of section .text.system_init:

800041a4 <system_init>:
#endif
    __plic_set_feature(HPM_PLIC_BASE, plic_feature);
}

__attribute__((weak)) void system_init(void)
{
800041a4:	7179                	addi	sp,sp,-48
800041a6:	d606                	sw	ra,44(sp)

800041a8 <.LBB16>:
#ifndef CONFIG_NOT_ENALBE_ACCESS_TO_CYCLE_CSR
    uint32_t mcounteren = read_csr(CSR_MCOUNTEREN);
800041a8:	306027f3          	csrr	a5,mcounteren
800041ac:	ce3e                	sw	a5,28(sp)
800041ae:	47f2                	lw	a5,28(sp)

800041b0 <.LBE16>:
800041b0:	cc3e                	sw	a5,24(sp)
    write_csr(CSR_MCOUNTEREN, mcounteren | 1); /* Enable MCYCLE */
800041b2:	47e2                	lw	a5,24(sp)
800041b4:	0017e793          	ori	a5,a5,1
800041b8:	30679073          	csrw	mcounteren,a5
800041bc:	47a1                	li	a5,8
800041be:	c83e                	sw	a5,16(sp)

800041c0 <.LBB17>:
    return read_clear_csr(CSR_MSTATUS, mask);
800041c0:	c602                	sw	zero,12(sp)
800041c2:	47c2                	lw	a5,16(sp)
800041c4:	3007b7f3          	csrrc	a5,mstatus,a5
800041c8:	c63e                	sw	a5,12(sp)
800041ca:	47b2                	lw	a5,12(sp)

800041cc <.LBE19>:
800041cc:	0001                	nop

800041ce <.LBB20>:
    clear_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
800041ce:	28b01793          	bseti	a5,zero,0xb
800041d2:	3047b073          	csrc	mie,a5
}
800041d6:	0001                	nop

800041d8 <.LBE20>:
    disable_irq_from_intc();
#ifdef USE_S_MODE_IRQ
    disable_s_irq_from_intc();
#endif

    enable_plic_feature();
800041d8:	791020ef          	jal	80007168 <enable_plic_feature>

800041dc <.LBB22>:
    set_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
800041dc:	28b01793          	bseti	a5,zero,0xb
800041e0:	3047a073          	csrs	mie,a5
}
800041e4:	0001                	nop
800041e6:	47a1                	li	a5,8
800041e8:	ca3e                	sw	a5,20(sp)

800041ea <.LBB24>:
    set_csr(CSR_MSTATUS, mask);
800041ea:	47d2                	lw	a5,20(sp)
800041ec:	3007a073          	csrs	mstatus,a5
}
800041f0:	0001                	nop

800041f2 <.LBE24>:
#endif

#if defined(CONFIG_ENABLE_BPOR_RETENTION) && CONFIG_ENABLE_BPOR_RETENTION
    bpor_enable_reg_value_retention(HPM_BPOR);
#endif
}
800041f2:	0001                	nop
800041f4:	50b2                	lw	ra,44(sp)
800041f6:	6145                	addi	sp,sp,48
800041f8:	8082                	ret

Disassembly of section .text.sysctl_resource_target_is_busy:

800041fa <sysctl_resource_target_is_busy>:
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] resource target resource index
 * @return true if target resource is busy
 */
static inline bool sysctl_resource_target_is_busy(SYSCTL_Type *ptr, sysctl_resource_t resource)
{
800041fa:	1141                	addi	sp,sp,-16
800041fc:	c62a                	sw	a0,12(sp)
800041fe:	87ae                	mv	a5,a1
80004200:	00f11523          	sh	a5,10(sp)
    return ptr->RESOURCE[resource] & SYSCTL_RESOURCE_LOC_BUSY_MASK;
80004204:	00a15783          	lhu	a5,10(sp)
80004208:	4732                	lw	a4,12(sp)
8000420a:	078a                	slli	a5,a5,0x2
8000420c:	97ba                	add	a5,a5,a4
8000420e:	4398                	lw	a4,0(a5)
80004210:	400007b7          	lui	a5,0x40000
80004214:	8ff9                	and	a5,a5,a4
80004216:	00f037b3          	snez	a5,a5
8000421a:	0ff7f793          	zext.b	a5,a5
}
8000421e:	853e                	mv	a0,a5
80004220:	0141                	addi	sp,sp,16
80004222:	8082                	ret

Disassembly of section .text.sysctl_config_clock:

80004224 <sysctl_config_clock>:
    }
    return status_success;
}

hpm_stat_t sysctl_config_clock(SYSCTL_Type *ptr, clock_node_t node_index, clock_source_t source, uint32_t divide_by)
{
80004224:	7179                	addi	sp,sp,-48
80004226:	d606                	sw	ra,44(sp)
80004228:	c62a                	sw	a0,12(sp)
8000422a:	87ae                	mv	a5,a1
8000422c:	8732                	mv	a4,a2
8000422e:	c236                	sw	a3,4(sp)
80004230:	00f105a3          	sb	a5,11(sp)
80004234:	87ba                	mv	a5,a4
80004236:	00f10523          	sb	a5,10(sp)
    uint32_t node = (uint32_t) node_index;
8000423a:	00b14783          	lbu	a5,11(sp)
8000423e:	ce3e                	sw	a5,28(sp)
    if (node >= clock_node_adc_start) {
80004240:	4772                	lw	a4,28(sp)
80004242:	04800793          	li	a5,72
80004246:	00e7f463          	bgeu	a5,a4,8000424e <.L103>
        return status_invalid_argument;
8000424a:	4789                	li	a5,2
8000424c:	a095                	j	800042b0 <.L104>

8000424e <.L103>:
    }

    if (source >= clock_source_general_source_end) {
8000424e:	00a14703          	lbu	a4,10(sp)
80004252:	479d                	li	a5,7
80004254:	00e7f463          	bgeu	a5,a4,8000425c <.L105>
        return status_invalid_argument;
80004258:	4789                	li	a5,2
8000425a:	a899                	j	800042b0 <.L104>

8000425c <.L105>:
    }
    ptr->CLOCK[node] = (ptr->CLOCK[node] & ~(SYSCTL_CLOCK_MUX_MASK | SYSCTL_CLOCK_DIV_MASK)) |
8000425c:	4732                	lw	a4,12(sp)
8000425e:	47f2                	lw	a5,28(sp)
80004260:	60078793          	addi	a5,a5,1536 # 40000600 <_extram_size+0x3e000600>
80004264:	078a                	slli	a5,a5,0x2
80004266:	97ba                	add	a5,a5,a4
80004268:	439c                	lw	a5,0(a5)
8000426a:	8007f713          	andi	a4,a5,-2048
        (SYSCTL_CLOCK_MUX_SET(source) | SYSCTL_CLOCK_DIV_SET(divide_by - 1));
8000426e:	00a14783          	lbu	a5,10(sp)
80004272:	07a2                	slli	a5,a5,0x8
80004274:	7007f693          	andi	a3,a5,1792
80004278:	4792                	lw	a5,4(sp)
8000427a:	17fd                	addi	a5,a5,-1
8000427c:	0ff7f793          	zext.b	a5,a5
80004280:	8fd5                	or	a5,a5,a3
    ptr->CLOCK[node] = (ptr->CLOCK[node] & ~(SYSCTL_CLOCK_MUX_MASK | SYSCTL_CLOCK_DIV_MASK)) |
80004282:	8f5d                	or	a4,a4,a5
80004284:	46b2                	lw	a3,12(sp)
80004286:	47f2                	lw	a5,28(sp)
80004288:	60078793          	addi	a5,a5,1536
8000428c:	078a                	slli	a5,a5,0x2
8000428e:	97b6                	add	a5,a5,a3
80004290:	c398                	sw	a4,0(a5)
    while (sysctl_clock_target_is_busy(ptr, node)) {
80004292:	0001                	nop

80004294 <.L106>:
80004294:	45f2                	lw	a1,28(sp)
80004296:	4532                	lw	a0,12(sp)
80004298:	6fd020ef          	jal	80007194 <sysctl_clock_target_is_busy>
8000429c:	87aa                	mv	a5,a0
8000429e:	fbfd                	bnez	a5,80004294 <.L106>
    }
    if ((node == clock_node_cpu0) || (node == clock_node_cpu1)) {
800042a0:	47f2                	lw	a5,28(sp)
800042a2:	c789                	beqz	a5,800042ac <.L107>
800042a4:	4772                	lw	a4,28(sp)
800042a6:	4789                	li	a5,2
800042a8:	00f71363          	bne	a4,a5,800042ae <.L108>

800042ac <.L107>:
        clock_update_core_clock();
800042ac:	2eb9                	jal	8000460a <clock_update_core_clock>

800042ae <.L108>:
    }
    return status_success;
800042ae:	4781                	li	a5,0

800042b0 <.L104>:
}
800042b0:	853e                	mv	a0,a5
800042b2:	50b2                	lw	ra,44(sp)
800042b4:	6145                	addi	sp,sp,48
800042b6:	8082                	ret

Disassembly of section .text.hpm_csr_get_core_cycle:

800042b8 <hpm_csr_get_core_cycle>:
 *          - in user mode if the device supports M/U mode
 *
 * @return CSR cycle value in 64-bit
 */
static inline uint64_t hpm_csr_get_core_cycle(void)
{
800042b8:	7179                	addi	sp,sp,-48

800042ba <.LBB2>:
    uint64_t result;
    uint32_t resultl_first = read_csr(CSR_CYCLE);
800042ba:	c0002f73          	rdcycle	t5
800042be:	d27a                	sw	t5,36(sp)
800042c0:	5f12                	lw	t5,36(sp)

800042c2 <.LBE2>:
800042c2:	d07a                	sw	t5,32(sp)

800042c4 <.LBB3>:
    uint32_t resulth = read_csr(CSR_CYCLEH);
800042c4:	c8002f73          	rdcycleh	t5
800042c8:	ce7a                	sw	t5,28(sp)
800042ca:	4f72                	lw	t5,28(sp)

800042cc <.LBE3>:
800042cc:	cc7a                	sw	t5,24(sp)

800042ce <.LBB4>:
    uint32_t resultl_second = read_csr(CSR_CYCLE);
800042ce:	c0002f73          	rdcycle	t5
800042d2:	ca7a                	sw	t5,20(sp)
800042d4:	4f52                	lw	t5,20(sp)

800042d6 <.LBE4>:
800042d6:	c87a                	sw	t5,16(sp)
    if (resultl_first < resultl_second) {
800042d8:	5f82                	lw	t6,32(sp)
800042da:	4f42                	lw	t5,16(sp)
800042dc:	03eff263          	bgeu	t6,t5,80004300 <.L2>
        result = ((uint64_t)resulth << 32) | resultl_first; /* if CYCLE didn't roll over, return the value directly */
800042e0:	47e2                	lw	a5,24(sp)
800042e2:	8e3e                	mv	t3,a5
800042e4:	4e81                	li	t4,0
800042e6:	000e1693          	slli	a3,t3,0x0
800042ea:	4601                	li	a2,0
800042ec:	5782                	lw	a5,32(sp)
800042ee:	883e                	mv	a6,a5
800042f0:	4881                	li	a7,0
800042f2:	010667b3          	or	a5,a2,a6
800042f6:	d43e                	sw	a5,40(sp)
800042f8:	0116e7b3          	or	a5,a3,a7
800042fc:	d63e                	sw	a5,44(sp)
800042fe:	a025                	j	80004326 <.L3>

80004300 <.L2>:
    } else {
        resulth = read_csr(CSR_CYCLEH);
80004300:	c80026f3          	rdcycleh	a3
80004304:	c636                	sw	a3,12(sp)
80004306:	46b2                	lw	a3,12(sp)

80004308 <.LBE5>:
80004308:	cc36                	sw	a3,24(sp)
        result = ((uint64_t)resulth << 32) | resultl_second; /* if CYCLE rolled over, need to get the CYCLEH again */
8000430a:	46e2                	lw	a3,24(sp)
8000430c:	8336                	mv	t1,a3
8000430e:	4381                	li	t2,0
80004310:	00031793          	slli	a5,t1,0x0
80004314:	4701                	li	a4,0
80004316:	46c2                	lw	a3,16(sp)
80004318:	8536                	mv	a0,a3
8000431a:	4581                	li	a1,0
8000431c:	00a766b3          	or	a3,a4,a0
80004320:	d436                	sw	a3,40(sp)
80004322:	8fcd                	or	a5,a5,a1
80004324:	d63e                	sw	a5,44(sp)

80004326 <.L3>:
    }
    return result;
80004326:	5722                	lw	a4,40(sp)
80004328:	57b2                	lw	a5,44(sp)
 }
8000432a:	853a                	mv	a0,a4
8000432c:	85be                	mv	a1,a5
8000432e:	6145                	addi	sp,sp,48
80004330:	8082                	ret

Disassembly of section .text.get_frequency_for_source:

80004332 <get_frequency_for_source>:
    }
    return clk_freq;
}

uint32_t get_frequency_for_source(clock_source_t source)
{
80004332:	7179                	addi	sp,sp,-48
80004334:	d606                	sw	ra,44(sp)
80004336:	87aa                	mv	a5,a0
80004338:	00f107a3          	sb	a5,15(sp)
    uint32_t clk_freq = 0UL;
8000433c:	ce02                	sw	zero,28(sp)
    switch (source) {
8000433e:	00f14783          	lbu	a5,15(sp)
80004342:	471d                	li	a4,7
80004344:	08f76763          	bltu	a4,a5,800043d2 <.L35>
80004348:	00279713          	slli	a4,a5,0x2
8000434c:	96418793          	addi	a5,gp,-1692 # 800031fc <.L37>
80004350:	97ba                	add	a5,a5,a4
80004352:	439c                	lw	a5,0(a5)
80004354:	8782                	jr	a5

80004356 <.L44>:
    case clock_source_osc0_clk0:
        clk_freq = FREQ_PRESET1_OSC0_CLK0;
80004356:	016e37b7          	lui	a5,0x16e3
8000435a:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
8000435e:	ce3e                	sw	a5,28(sp)
        break;
80004360:	a89d                	j	800043d6 <.L45>

80004362 <.L43>:
    case clock_source_pll0_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll0, pllctlv2_clk0);
80004362:	4601                	li	a2,0
80004364:	4581                	li	a1,0
80004366:	f40c0537          	lui	a0,0xf40c0
8000436a:	302040ef          	jal	8000866c <pllctlv2_get_pll_postdiv_freq_in_hz>
8000436e:	ce2a                	sw	a0,28(sp)
        break;
80004370:	a09d                	j	800043d6 <.L45>

80004372 <.L42>:
    case clock_source_pll0_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll0, pllctlv2_clk1);
80004372:	4605                	li	a2,1
80004374:	4581                	li	a1,0
80004376:	f40c0537          	lui	a0,0xf40c0
8000437a:	2f2040ef          	jal	8000866c <pllctlv2_get_pll_postdiv_freq_in_hz>
8000437e:	ce2a                	sw	a0,28(sp)
        break;
80004380:	a899                	j	800043d6 <.L45>

80004382 <.L41>:
    case clock_source_pll1_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk0);
80004382:	4601                	li	a2,0
80004384:	4585                	li	a1,1
80004386:	f40c0537          	lui	a0,0xf40c0
8000438a:	2e2040ef          	jal	8000866c <pllctlv2_get_pll_postdiv_freq_in_hz>
8000438e:	ce2a                	sw	a0,28(sp)
        break;
80004390:	a099                	j	800043d6 <.L45>

80004392 <.L40>:
    case clock_source_pll1_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk1);
80004392:	4605                	li	a2,1
80004394:	4585                	li	a1,1
80004396:	f40c0537          	lui	a0,0xf40c0
8000439a:	2d2040ef          	jal	8000866c <pllctlv2_get_pll_postdiv_freq_in_hz>
8000439e:	ce2a                	sw	a0,28(sp)
        break;
800043a0:	a81d                	j	800043d6 <.L45>

800043a2 <.L39>:
    case clock_source_pll1_clk2:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk2);
800043a2:	4609                	li	a2,2
800043a4:	4585                	li	a1,1
800043a6:	f40c0537          	lui	a0,0xf40c0
800043aa:	2c2040ef          	jal	8000866c <pllctlv2_get_pll_postdiv_freq_in_hz>
800043ae:	ce2a                	sw	a0,28(sp)
        break;
800043b0:	a01d                	j	800043d6 <.L45>

800043b2 <.L38>:
    case clock_source_pll2_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll2, pllctlv2_clk0);
800043b2:	4601                	li	a2,0
800043b4:	4589                	li	a1,2
800043b6:	f40c0537          	lui	a0,0xf40c0
800043ba:	2b2040ef          	jal	8000866c <pllctlv2_get_pll_postdiv_freq_in_hz>
800043be:	ce2a                	sw	a0,28(sp)
        break;
800043c0:	a819                	j	800043d6 <.L45>

800043c2 <.L36>:
    case clock_source_pll2_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll2, pllctlv2_clk1);
800043c2:	4605                	li	a2,1
800043c4:	4589                	li	a1,2
800043c6:	f40c0537          	lui	a0,0xf40c0
800043ca:	2a2040ef          	jal	8000866c <pllctlv2_get_pll_postdiv_freq_in_hz>
800043ce:	ce2a                	sw	a0,28(sp)
        break;
800043d0:	a019                	j	800043d6 <.L45>

800043d2 <.L35>:
    default:
        clk_freq = 0UL;
800043d2:	ce02                	sw	zero,28(sp)
        break;
800043d4:	0001                	nop

800043d6 <.L45>:
    }

    return clk_freq;
800043d6:	47f2                	lw	a5,28(sp)
}
800043d8:	853e                	mv	a0,a5
800043da:	50b2                	lw	ra,44(sp)
800043dc:	6145                	addi	sp,sp,48
800043de:	8082                	ret

Disassembly of section .text.get_frequency_for_ip_in_common_group:

800043e0 <get_frequency_for_ip_in_common_group>:

static uint32_t get_frequency_for_ip_in_common_group(clock_node_t node)
{
800043e0:	7139                	addi	sp,sp,-64
800043e2:	de06                	sw	ra,60(sp)
800043e4:	87aa                	mv	a5,a0
800043e6:	00f107a3          	sb	a5,15(sp)
    uint32_t clk_freq = 0UL;
800043ea:	d602                	sw	zero,44(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(node);
800043ec:	00f14783          	lbu	a5,15(sp)
800043f0:	d43e                	sw	a5,40(sp)

    if (node_or_instance < clock_node_end) {
800043f2:	5722                	lw	a4,40(sp)
800043f4:	04e00793          	li	a5,78
800043f8:	04e7e563          	bltu	a5,a4,80004442 <.L48>

800043fc <.LBB6>:
        uint32_t clk_node = (uint32_t) node_or_instance;
800043fc:	57a2                	lw	a5,40(sp)
800043fe:	d23e                	sw	a5,36(sp)

        uint32_t clk_div = 1UL + SYSCTL_CLOCK_DIV_GET(HPM_SYSCTL->CLOCK[clk_node]);
80004400:	f4000737          	lui	a4,0xf4000
80004404:	5792                	lw	a5,36(sp)
80004406:	60078793          	addi	a5,a5,1536
8000440a:	078a                	slli	a5,a5,0x2
8000440c:	97ba                	add	a5,a5,a4
8000440e:	439c                	lw	a5,0(a5)
80004410:	0ff7f793          	zext.b	a5,a5
80004414:	0785                	addi	a5,a5,1
80004416:	d03e                	sw	a5,32(sp)
        clock_source_t clk_mux = (clock_source_t) SYSCTL_CLOCK_MUX_GET(HPM_SYSCTL->CLOCK[clk_node]);
80004418:	f4000737          	lui	a4,0xf4000
8000441c:	5792                	lw	a5,36(sp)
8000441e:	60078793          	addi	a5,a5,1536
80004422:	078a                	slli	a5,a5,0x2
80004424:	97ba                	add	a5,a5,a4
80004426:	439c                	lw	a5,0(a5)
80004428:	83a1                	srli	a5,a5,0x8
8000442a:	8b9d                	andi	a5,a5,7
8000442c:	00f10fa3          	sb	a5,31(sp)
        clk_freq = get_frequency_for_source(clk_mux) / clk_div;
80004430:	01f14783          	lbu	a5,31(sp)
80004434:	853e                	mv	a0,a5
80004436:	3df5                	jal	80004332 <get_frequency_for_source>
80004438:	872a                	mv	a4,a0
8000443a:	5782                	lw	a5,32(sp)
8000443c:	02f757b3          	divu	a5,a4,a5
80004440:	d63e                	sw	a5,44(sp)

80004442 <.L48>:
    }
    return clk_freq;
80004442:	57b2                	lw	a5,44(sp)
}
80004444:	853e                	mv	a0,a5
80004446:	50f2                	lw	ra,60(sp)
80004448:	6121                	addi	sp,sp,64
8000444a:	8082                	ret

Disassembly of section .text.get_frequency_for_i2s:

8000444c <get_frequency_for_i2s>:
    }
    return clk_freq;
}

static uint32_t get_frequency_for_i2s(uint32_t instance)
{
8000444c:	7179                	addi	sp,sp,-48
8000444e:	d606                	sw	ra,44(sp)
80004450:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
80004452:	ce02                	sw	zero,28(sp)
    clock_node_t node;
    uint32_t mux_in_reg;

    if (instance < I2S_INSTANCE_NUM) {
80004454:	4732                	lw	a4,12(sp)
80004456:	4785                	li	a5,1
80004458:	04e7e763          	bltu	a5,a4,800044a6 <.L56>
        mux_in_reg = SYSCTL_I2SCLK_MUX_GET(HPM_SYSCTL->I2SCLK[instance]);
8000445c:	f4000737          	lui	a4,0xf4000
80004460:	47b2                	lw	a5,12(sp)
80004462:	70478793          	addi	a5,a5,1796
80004466:	078a                	slli	a5,a5,0x2
80004468:	97ba                	add	a5,a5,a4
8000446a:	439c                	lw	a5,0(a5)
8000446c:	83a1                	srli	a5,a5,0x8
8000446e:	8b85                	andi	a5,a5,1
80004470:	ca3e                	sw	a5,20(sp)
        if (mux_in_reg == 0) {
80004472:	47d2                	lw	a5,20(sp)
80004474:	eb89                	bnez	a5,80004486 <.L57>
            node = clock_node_aud0 + instance;
80004476:	47b2                	lw	a5,12(sp)
80004478:	0ff7f793          	zext.b	a5,a5
8000447c:	03578793          	addi	a5,a5,53
80004480:	00f10da3          	sb	a5,27(sp)
80004484:	a821                	j	8000449c <.L58>

80004486 <.L57>:
        } else if (instance == 0) {
80004486:	47b2                	lw	a5,12(sp)
80004488:	e791                	bnez	a5,80004494 <.L59>
            node = clock_node_aud1;
8000448a:	03600793          	li	a5,54
8000448e:	00f10da3          	sb	a5,27(sp)
80004492:	a029                	j	8000449c <.L58>

80004494 <.L59>:
        } else {
            node = clock_node_aud0;
80004494:	03500793          	li	a5,53
80004498:	00f10da3          	sb	a5,27(sp)

8000449c <.L58>:
        }
        clk_freq = get_frequency_for_ip_in_common_group(node);
8000449c:	01b14783          	lbu	a5,27(sp)
800044a0:	853e                	mv	a0,a5
800044a2:	3f3d                	jal	800043e0 <get_frequency_for_ip_in_common_group>
800044a4:	ce2a                	sw	a0,28(sp)

800044a6 <.L56>:
    }

    return clk_freq;
800044a6:	47f2                	lw	a5,28(sp)
}
800044a8:	853e                	mv	a0,a5
800044aa:	50b2                	lw	ra,44(sp)
800044ac:	6145                	addi	sp,sp,48
800044ae:	8082                	ret

Disassembly of section .text.clock_set_adc_source:

800044b0 <clock_set_adc_source>:
    }
    return clk_divider;
}

hpm_stat_t clock_set_adc_source(clock_name_t clock_name, clk_src_t src)
{
800044b0:	1101                	addi	sp,sp,-32
800044b2:	c62a                	sw	a0,12(sp)
800044b4:	87ae                	mv	a5,a1
800044b6:	00f105a3          	sb	a5,11(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
800044ba:	47b2                	lw	a5,12(sp)
800044bc:	83a1                	srli	a5,a5,0x8
800044be:	0ff7f793          	zext.b	a5,a5
800044c2:	ce3e                	sw	a5,28(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
800044c4:	47b2                	lw	a5,12(sp)
800044c6:	0ff7f793          	zext.b	a5,a5
800044ca:	cc3e                	sw	a5,24(sp)

    if ((clk_src_type != CLK_SRC_GROUP_ADC) || (node_or_instance >= ADC_INSTANCE_NUM)) {
800044cc:	4772                	lw	a4,28(sp)
800044ce:	4785                	li	a5,1
800044d0:	00f71663          	bne	a4,a5,800044dc <.L107>
800044d4:	4762                	lw	a4,24(sp)
800044d6:	478d                	li	a5,3
800044d8:	00e7f663          	bgeu	a5,a4,800044e4 <.L108>

800044dc <.L107>:
        return status_clk_invalid;
800044dc:	6795                	lui	a5,0x5
800044de:	5f278793          	addi	a5,a5,1522 # 55f2 <__HEAPSIZE__+0x15f2>
800044e2:	a899                	j	80004538 <.L109>

800044e4 <.L108>:
    }

    if ((src < clk_adc_src_ana0) || (src > clk_adc_src_ahb0)) {
800044e4:	00b14703          	lbu	a4,11(sp)
800044e8:	47bd                	li	a5,15
800044ea:	00e7f763          	bgeu	a5,a4,800044f8 <.L110>
800044ee:	00b14703          	lbu	a4,11(sp)
800044f2:	47c5                	li	a5,17
800044f4:	00e7f663          	bgeu	a5,a4,80004500 <.L111>

800044f8 <.L110>:
        return status_clk_src_invalid;
800044f8:	6795                	lui	a5,0x5
800044fa:	5f178793          	addi	a5,a5,1521 # 55f1 <__HEAPSIZE__+0x15f1>
800044fe:	a82d                	j	80004538 <.L109>

80004500 <.L111>:
    }

    uint32_t clk_src_index = GET_CLK_SRC_INDEX(src);
80004500:	00b14783          	lbu	a5,11(sp)
80004504:	8bbd                	andi	a5,a5,15
80004506:	ca3e                	sw	a5,20(sp)
    HPM_SYSCTL->ADCCLK[node_or_instance] =
            (HPM_SYSCTL->ADCCLK[node_or_instance] & ~SYSCTL_ADCCLK_MUX_MASK) | SYSCTL_ADCCLK_MUX_SET(clk_src_index);
80004508:	f4000737          	lui	a4,0xf4000
8000450c:	47e2                	lw	a5,24(sp)
8000450e:	70078793          	addi	a5,a5,1792
80004512:	078a                	slli	a5,a5,0x2
80004514:	97ba                	add	a5,a5,a4
80004516:	439c                	lw	a5,0(a5)
80004518:	eff7f713          	andi	a4,a5,-257
8000451c:	47d2                	lw	a5,20(sp)
8000451e:	07a2                	slli	a5,a5,0x8
80004520:	1007f793          	andi	a5,a5,256
    HPM_SYSCTL->ADCCLK[node_or_instance] =
80004524:	f40006b7          	lui	a3,0xf4000
            (HPM_SYSCTL->ADCCLK[node_or_instance] & ~SYSCTL_ADCCLK_MUX_MASK) | SYSCTL_ADCCLK_MUX_SET(clk_src_index);
80004528:	8f5d                	or	a4,a4,a5
    HPM_SYSCTL->ADCCLK[node_or_instance] =
8000452a:	47e2                	lw	a5,24(sp)
8000452c:	70078793          	addi	a5,a5,1792
80004530:	078a                	slli	a5,a5,0x2
80004532:	97b6                	add	a5,a5,a3
80004534:	c398                	sw	a4,0(a5)

    return status_success;
80004536:	4781                	li	a5,0

80004538 <.L109>:
}
80004538:	853e                	mv	a0,a5
8000453a:	6105                	addi	sp,sp,32
8000453c:	8082                	ret

Disassembly of section .text.clock_add_to_group:

8000453e <clock_add_to_group>:
{
    switch_ip_clock(clock_name, CLOCK_OFF);
}

void clock_add_to_group(clock_name_t clock_name, uint32_t group)
{
8000453e:	7179                	addi	sp,sp,-48
80004540:	d606                	sw	ra,44(sp)
80004542:	c62a                	sw	a0,12(sp)
80004544:	c42e                	sw	a1,8(sp)
    uint32_t resource = GET_CLK_RESOURCE_FROM_NAME(clock_name);
80004546:	47b2                	lw	a5,12(sp)
80004548:	83c1                	srli	a5,a5,0x10
8000454a:	ce3e                	sw	a5,28(sp)

    if (resource < sysctl_resource_end) {
8000454c:	4772                	lw	a4,28(sp)
8000454e:	17b00793          	li	a5,379
80004552:	00e7ef63          	bltu	a5,a4,80004570 <.L155>
        sysctl_enable_group_resource(HPM_SYSCTL, group, resource, true);
80004556:	47a2                	lw	a5,8(sp)
80004558:	0ff7f793          	zext.b	a5,a5
8000455c:	4772                	lw	a4,28(sp)
8000455e:	08074733          	zext.h	a4,a4
80004562:	4685                	li	a3,1
80004564:	863a                	mv	a2,a4
80004566:	85be                	mv	a1,a5
80004568:	f4000537          	lui	a0,0xf4000
8000456c:	451020ef          	jal	800071bc <sysctl_enable_group_resource>

80004570 <.L155>:
    }
}
80004570:	0001                	nop
80004572:	50b2                	lw	ra,44(sp)
80004574:	6145                	addi	sp,sp,48
80004576:	8082                	ret

Disassembly of section .text.clock_cpu_delay_ms:

80004578 <clock_cpu_delay_ms>:
    while (hpm_csr_get_core_cycle() < expected_ticks) {
    }
}

void clock_cpu_delay_ms(uint32_t ms)
{
80004578:	715d                	addi	sp,sp,-80
8000457a:	c686                	sw	ra,76(sp)
8000457c:	c4a2                	sw	s0,72(sp)
8000457e:	c2a6                	sw	s1,68(sp)
80004580:	c0ca                	sw	s2,64(sp)
80004582:	de4e                	sw	s3,60(sp)
80004584:	dc52                	sw	s4,56(sp)
80004586:	da56                	sw	s5,52(sp)
80004588:	d85a                	sw	s6,48(sp)
8000458a:	d65e                	sw	s7,44(sp)
8000458c:	c62a                	sw	a0,12(sp)
    uint64_t expected_ticks = hpm_csr_get_core_cycle() + (uint64_t)clock_get_core_clock_ticks_per_ms() * (uint64_t)ms;
8000458e:	332d                	jal	800042b8 <hpm_csr_get_core_cycle>
80004590:	8b2a                	mv	s6,a0
80004592:	8bae                	mv	s7,a1
80004594:	01e030ef          	jal	800075b2 <clock_get_core_clock_ticks_per_ms>
80004598:	87aa                	mv	a5,a0
8000459a:	8a3e                	mv	s4,a5
8000459c:	4a81                	li	s5,0
8000459e:	47b2                	lw	a5,12(sp)
800045a0:	893e                	mv	s2,a5
800045a2:	4981                	li	s3,0
800045a4:	032a8733          	mul	a4,s5,s2
800045a8:	034987b3          	mul	a5,s3,s4
800045ac:	97ba                	add	a5,a5,a4
800045ae:	032a0733          	mul	a4,s4,s2
800045b2:	032a34b3          	mulhu	s1,s4,s2
800045b6:	843a                	mv	s0,a4
800045b8:	97a6                	add	a5,a5,s1
800045ba:	84be                	mv	s1,a5
800045bc:	008b0733          	add	a4,s6,s0
800045c0:	86ba                	mv	a3,a4
800045c2:	0166b6b3          	sltu	a3,a3,s6
800045c6:	009b87b3          	add	a5,s7,s1
800045ca:	96be                	add	a3,a3,a5
800045cc:	87b6                	mv	a5,a3
800045ce:	cc3a                	sw	a4,24(sp)
800045d0:	ce3e                	sw	a5,28(sp)
    while (hpm_csr_get_core_cycle() < expected_ticks) {
800045d2:	0001                	nop

800045d4 <.L179>:
800045d4:	31d5                	jal	800042b8 <hpm_csr_get_core_cycle>
800045d6:	872a                	mv	a4,a0
800045d8:	87ae                	mv	a5,a1
800045da:	46f2                	lw	a3,28(sp)
800045dc:	863e                	mv	a2,a5
800045de:	fed66be3          	bltu	a2,a3,800045d4 <.L179>
800045e2:	46f2                	lw	a3,28(sp)
800045e4:	863e                	mv	a2,a5
800045e6:	00c69663          	bne	a3,a2,800045f2 <.L181>
800045ea:	46e2                	lw	a3,24(sp)
800045ec:	87ba                	mv	a5,a4
800045ee:	fed7e3e3          	bltu	a5,a3,800045d4 <.L179>

800045f2 <.L181>:
    }
}
800045f2:	0001                	nop
800045f4:	40b6                	lw	ra,76(sp)
800045f6:	4426                	lw	s0,72(sp)
800045f8:	4496                	lw	s1,68(sp)
800045fa:	4906                	lw	s2,64(sp)
800045fc:	59f2                	lw	s3,60(sp)
800045fe:	5a62                	lw	s4,56(sp)
80004600:	5ad2                	lw	s5,52(sp)
80004602:	5b42                	lw	s6,48(sp)
80004604:	5bb2                	lw	s7,44(sp)
80004606:	6161                	addi	sp,sp,80
80004608:	8082                	ret

Disassembly of section .text.clock_update_core_clock:

8000460a <clock_update_core_clock>:

void clock_update_core_clock(void)
{
8000460a:	1101                	addi	sp,sp,-32
8000460c:	ce06                	sw	ra,28(sp)

8000460e <.LBB14>:
    uint32_t hart_id = read_csr(CSR_MHARTID);
8000460e:	f14027f3          	csrr	a5,mhartid
80004612:	c63e                	sw	a5,12(sp)
80004614:	47b2                	lw	a5,12(sp)

80004616 <.LBE14>:
80004616:	c43e                	sw	a5,8(sp)
    clock_name_t cpu_clk_name = (hart_id == 1U) ? clock_cpu1 : clock_cpu0;
80004618:	4722                	lw	a4,8(sp)
8000461a:	4785                	li	a5,1
8000461c:	00f71663          	bne	a4,a5,80004628 <.L183>
80004620:	000807b7          	lui	a5,0x80
80004624:	0789                	addi	a5,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80004626:	a011                	j	8000462a <.L184>

80004628 <.L183>:
80004628:	4781                	li	a5,0

8000462a <.L184>:
8000462a:	c23e                	sw	a5,4(sp)
    hpm_core_clock = clock_get_frequency(cpu_clk_name);
8000462c:	4512                	lw	a0,4(sp)
8000462e:	4b7020ef          	jal	800072e4 <clock_get_frequency>
80004632:	872a                	mv	a4,a0
80004634:	012007b7          	lui	a5,0x1200
80004638:	02e7a023          	sw	a4,32(a5) # 1200020 <hpm_core_clock>
}
8000463c:	0001                	nop
8000463e:	40f2                	lw	ra,28(sp)
80004640:	6105                	addi	sp,sp,32
80004642:	8082                	ret

Disassembly of section .text.l1c_dc_enable:

80004644 <l1c_dc_enable>:
    }
#endif
}

void l1c_dc_enable(void)
{
80004644:	1101                	addi	sp,sp,-32
80004646:	ce06                	sw	ra,28(sp)

80004648 <.LBB48>:
#endif

/* get cache control register value */
ATTR_ALWAYS_INLINE static inline uint32_t l1c_get_control(void)
{
    return read_csr(CSR_MCACHE_CTL);
80004648:	7ca027f3          	csrr	a5,0x7ca
8000464c:	c63e                	sw	a5,12(sp)
8000464e:	47b2                	lw	a5,12(sp)

80004650 <.LBE52>:
80004650:	0001                	nop

80004652 <.LBE50>:
}

ATTR_ALWAYS_INLINE static inline bool l1c_dc_is_enabled(void)
{
    return l1c_get_control() & HPM_MCACHE_CTL_DC_EN_MASK;
80004652:	8b89                	andi	a5,a5,2
80004654:	00f037b3          	snez	a5,a5
80004658:	0ff7f793          	zext.b	a5,a5

8000465c <.LBE48>:
    if (!l1c_dc_is_enabled()) {
8000465c:	0017c793          	xori	a5,a5,1
80004660:	0ff7f793          	zext.b	a5,a5
80004664:	c791                	beqz	a5,80004670 <.L11>
#ifdef L1C_DC_DISABLE_WRITEAROUND_ON_ENABLE
        l1c_dc_disable_writearound();
#else
        l1c_dc_enable_writearound();
80004666:	2081                	jal	800046a6 <l1c_dc_enable_writearound>
#endif
        set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DPREF_EN_MASK | HPM_MCACHE_CTL_DC_EN_MASK);
80004668:	40200793          	li	a5,1026
8000466c:	7ca7a073          	csrs	0x7ca,a5

80004670 <.L11>:
    }
}
80004670:	0001                	nop
80004672:	40f2                	lw	ra,28(sp)
80004674:	6105                	addi	sp,sp,32
80004676:	8082                	ret

Disassembly of section .text.l1c_ic_enable:

80004678 <l1c_ic_enable>:
        clear_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DC_EN_MASK);
    }
}

void l1c_ic_enable(void)
{
80004678:	1141                	addi	sp,sp,-16

8000467a <.LBB58>:
    return read_csr(CSR_MCACHE_CTL);
8000467a:	7ca027f3          	csrr	a5,0x7ca
8000467e:	c63e                	sw	a5,12(sp)
80004680:	47b2                	lw	a5,12(sp)

80004682 <.LBE62>:
80004682:	0001                	nop

80004684 <.LBE60>:
}

ATTR_ALWAYS_INLINE static inline bool l1c_ic_is_enabled(void)
{
    return l1c_get_control() & HPM_MCACHE_CTL_IC_EN_MASK;
80004684:	8b85                	andi	a5,a5,1
80004686:	00f037b3          	snez	a5,a5
8000468a:	0ff7f793          	zext.b	a5,a5

8000468e <.LBE58>:
    if (!l1c_ic_is_enabled()) {
8000468e:	0017c793          	xori	a5,a5,1
80004692:	0ff7f793          	zext.b	a5,a5
80004696:	c789                	beqz	a5,800046a0 <.L21>
        set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_IPREF_EN_MASK
80004698:	30100793          	li	a5,769
8000469c:	7ca7a073          	csrs	0x7ca,a5

800046a0 <.L21>:
                              | HPM_MCACHE_CTL_CCTL_SUEN_MASK
                              | HPM_MCACHE_CTL_IC_EN_MASK);
    }
}
800046a0:	0001                	nop
800046a2:	0141                	addi	sp,sp,16
800046a4:	8082                	ret

Disassembly of section .text.l1c_dc_enable_writearound:

800046a6 <l1c_dc_enable_writearound>:
    l1c_op(HPM_L1C_CCTL_CMD_L1I_VA_UNLOCK, address, size);
}

void l1c_dc_enable_writearound(void)
{
    set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DC_WAROUND_MASK);
800046a6:	6799                	lui	a5,0x6
800046a8:	7ca7a073          	csrs	0x7ca,a5
}
800046ac:	0001                	nop
800046ae:	8082                	ret

Disassembly of section .text.sysctl_clock_set_preset:

800046b0 <sysctl_clock_set_preset>:
 *
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] preset preset
 */
static inline void sysctl_clock_set_preset(SYSCTL_Type *ptr, sysctl_preset_t preset)
{
800046b0:	1141                	addi	sp,sp,-16
800046b2:	c62a                	sw	a0,12(sp)
800046b4:	87ae                	mv	a5,a1
800046b6:	00f105a3          	sb	a5,11(sp)
    ptr->GLOBAL00 = (ptr->GLOBAL00 & ~SYSCTL_GLOBAL00_MUX_MASK) | SYSCTL_GLOBAL00_MUX_SET(preset);
800046ba:	4732                	lw	a4,12(sp)
800046bc:	6789                	lui	a5,0x2
800046be:	97ba                	add	a5,a5,a4
800046c0:	439c                	lw	a5,0(a5)
800046c2:	f007f713          	andi	a4,a5,-256
800046c6:	00b14783          	lbu	a5,11(sp)
800046ca:	8f5d                	or	a4,a4,a5
800046cc:	46b2                	lw	a3,12(sp)
800046ce:	6789                	lui	a5,0x2
800046d0:	97b6                	add	a5,a5,a3
800046d2:	c398                	sw	a4,0(a5)
}
800046d4:	0001                	nop
800046d6:	0141                	addi	sp,sp,16
800046d8:	8082                	ret

Disassembly of section .text.pllctlv2_xtal_set_rampup_time:

800046da <pllctlv2_xtal_set_rampup_time>:
 * @param [in] ptr Base address of the PLLCTLV2 peripheral
 * @param [in] rc24m_cycles Number of RC24M clock cycles for the ramp-up period
 * @note The ramp-up time affects how quickly the crystal oscillator reaches stable operation
 */
static inline void pllctlv2_xtal_set_rampup_time(PLLCTLV2_Type *ptr, uint32_t rc24m_cycles)
{
800046da:	1141                	addi	sp,sp,-16
800046dc:	c62a                	sw	a0,12(sp)
800046de:	c42e                	sw	a1,8(sp)
    ptr->XTAL = (ptr->XTAL & ~PLLCTLV2_XTAL_RAMP_TIME_MASK) | PLLCTLV2_XTAL_RAMP_TIME_SET(rc24m_cycles);
800046e0:	47b2                	lw	a5,12(sp)
800046e2:	4398                	lw	a4,0(a5)
800046e4:	fff007b7          	lui	a5,0xfff00
800046e8:	8f7d                	and	a4,a4,a5
800046ea:	46a2                	lw	a3,8(sp)
800046ec:	001007b7          	lui	a5,0x100
800046f0:	17fd                	addi	a5,a5,-1 # fffff <__AXI_SRAM_segment_size__+0x7ffff>
800046f2:	8ff5                	and	a5,a5,a3
800046f4:	8f5d                	or	a4,a4,a5
800046f6:	47b2                	lw	a5,12(sp)
800046f8:	c398                	sw	a4,0(a5)
}
800046fa:	0001                	nop
800046fc:	0141                	addi	sp,sp,16
800046fe:	8082                	ret

Disassembly of section .text.board_print_banner:

80004700 <board_print_banner>:
    init_uart_pins(ptr);
    board_init_uart_clock(ptr);
}

void board_print_banner(void)
{
80004700:	d8010113          	addi	sp,sp,-640
80004704:	26112e23          	sw	ra,636(sp)
    const uint8_t banner[] = { "\n\
80004708:	d5c18713          	addi	a4,gp,-676 # 800035f4 <.LC14>
8000470c:	878a                	mv	a5,sp
8000470e:	86ba                	mv	a3,a4
80004710:	26f00713          	li	a4,623
80004714:	863a                	mv	a2,a4
80004716:	85b6                	mv	a1,a3
80004718:	853e                	mv	a0,a5
8000471a:	376010ef          	jal	80005a90 <memcpy>
\\__|  \\__|\\__|      \\__|     \\__|\\__| \\_______|\\__|       \\______/\n\
----------------------------------------------------------------------\n" };
#ifdef SDK_VERSION_STRING
    printf("hpm_sdk: %s\n", SDK_VERSION_STRING);
#endif
    printf("%s", banner);
8000471e:	878a                	mv	a5,sp
80004720:	85be                	mv	a1,a5
80004722:	d5818513          	addi	a0,gp,-680 # 800035f0 <.LC15>
80004726:	67a010ef          	jal	80005da0 <printf>
}
8000472a:	0001                	nop
8000472c:	27c12083          	lw	ra,636(sp)
80004730:	28010113          	addi	sp,sp,640
80004734:	8082                	ret

Disassembly of section .text.board_init_clock:

80004736 <board_init_clock>:

    pmp_config(&pmp_entry[0], index);
}

void board_init_clock(void)
{
80004736:	1101                	addi	sp,sp,-32
80004738:	ce06                	sw	ra,28(sp)
    uint32_t cpu0_freq = clock_get_frequency(clock_cpu0);
8000473a:	4501                	li	a0,0
8000473c:	3a9020ef          	jal	800072e4 <clock_get_frequency>
80004740:	c62a                	sw	a0,12(sp)
    if (cpu0_freq == PLLCTL_SOC_PLL_REFCLK_FREQ) {
80004742:	4732                	lw	a4,12(sp)
80004744:	016e37b7          	lui	a5,0x16e3
80004748:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
8000474c:	00f71d63          	bne	a4,a5,80004766 <.L134>
        /* Configure the External OSC ramp-up time: ~9ms */
        pllctlv2_xtal_set_rampup_time(HPM_PLLCTLV2, 32ul * 1000ul * 9u);
80004750:	000467b7          	lui	a5,0x46
80004754:	50078593          	addi	a1,a5,1280 # 46500 <__DLM_segment_size__+0x6500>
80004758:	f40c0537          	lui	a0,0xf40c0
8000475c:	3fbd                	jal	800046da <pllctlv2_xtal_set_rampup_time>

        /* select clock setting preset1 */
        sysctl_clock_set_preset(HPM_SYSCTL, 2);
8000475e:	4589                	li	a1,2
80004760:	f4000537          	lui	a0,0xf4000
80004764:	37b1                	jal	800046b0 <sysctl_clock_set_preset>

80004766 <.L134>:
    }
    /* Add Clocks to group 0 */
    clock_add_to_group(clock_cpu0, 0);
80004766:	4581                	li	a1,0
80004768:	4501                	li	a0,0
8000476a:	3bd1                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_mchtmr0, 0);
8000476c:	4581                	li	a1,0
8000476e:	010607b7          	lui	a5,0x1060
80004772:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
80004776:	33e1                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_ahb0, 0);
80004778:	4581                	li	a1,0
8000477a:	010007b7          	lui	a5,0x1000
8000477e:	00478513          	addi	a0,a5,4 # 1000004 <_flash_size+0x4>
80004782:	3b75                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_axif, 0);
80004784:	4581                	li	a1,0
80004786:	77c1                	lui	a5,0xffff0
80004788:	00578513          	addi	a0,a5,5 # ffff0005 <__AHB_SRAM_segment_end__+0xfde8005>
8000478c:	3b4d                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_axis, 0);
8000478e:	4581                	li	a1,0
80004790:	010107b7          	lui	a5,0x1010
80004794:	00678513          	addi	a0,a5,6 # 1010006 <_flash_size+0x10006>
80004798:	335d                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_axic, 0);
8000479a:	4581                	li	a1,0
8000479c:	010207b7          	lui	a5,0x1020
800047a0:	00778513          	addi	a0,a5,7 # 1020007 <_flash_size+0x20007>
800047a4:	3b69                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_axin, 0);
800047a6:	4581                	li	a1,0
800047a8:	010307b7          	lui	a5,0x1030
800047ac:	00878513          	addi	a0,a5,8 # 1030008 <_flash_size+0x30008>
800047b0:	3379                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_rom0, 0);
800047b2:	4581                	li	a1,0
800047b4:	010407b7          	lui	a5,0x1040
800047b8:	60678513          	addi	a0,a5,1542 # 1040606 <_flash_size+0x40606>
800047bc:	3349                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_xpi0, 0);
800047be:	4581                	li	a1,0
800047c0:	016f07b7          	lui	a5,0x16f0
800047c4:	03f78513          	addi	a0,a5,63 # 16f003f <__SHARE_RAM_segment_end__+0x3f003f>
800047c8:	3b9d                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_lmm0, 0);
800047ca:	4581                	li	a1,0
800047cc:	010517b7          	lui	a5,0x1051
800047d0:	b0078513          	addi	a0,a5,-1280 # 1050b00 <_flash_size+0x50b00>
800047d4:	33ad                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_lmm1, 0);
800047d6:	4581                	li	a1,0
800047d8:	010517b7          	lui	a5,0x1051
800047dc:	c0078513          	addi	a0,a5,-1024 # 1050c00 <_flash_size+0x50c00>
800047e0:	3bb9                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_ram0, 0);
800047e2:	4581                	li	a1,0
800047e4:	017107b7          	lui	a5,0x1710
800047e8:	50078513          	addi	a0,a5,1280 # 1710500 <__SHARE_RAM_segment_end__+0x410500>
800047ec:	3b89                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_ram1, 0);
800047ee:	4581                	li	a1,0
800047f0:	017207b7          	lui	a5,0x1720
800047f4:	50178513          	addi	a0,a5,1281 # 1720501 <__SHARE_RAM_segment_end__+0x420501>
800047f8:	3399                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_hdma, 0);
800047fa:	4581                	li	a1,0
800047fc:	013b07b7          	lui	a5,0x13b0
80004800:	40078513          	addi	a0,a5,1024 # 13b0400 <__SHARE_RAM_segment_end__+0xb0400>
80004804:	3b2d                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_xdma, 0);
80004806:	4581                	li	a1,0
80004808:	017307b7          	lui	a5,0x1730
8000480c:	60478513          	addi	a0,a5,1540 # 1730604 <__SHARE_RAM_segment_end__+0x430604>
80004810:	333d                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_gpio, 0);
80004812:	4581                	li	a1,0
80004814:	013907b7          	lui	a5,0x1390
80004818:	40078513          	addi	a0,a5,1024 # 1390400 <__SHARE_RAM_segment_end__+0x90400>
8000481c:	330d                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_ptpc, 0);
8000481e:	4581                	li	a1,0
80004820:	015107b7          	lui	a5,0x1510
80004824:	40078513          	addi	a0,a5,1024 # 1510400 <__SHARE_RAM_segment_end__+0x210400>
80004828:	3b19                	jal	8000453e <clock_add_to_group>
    /* Motor Related */
    clock_add_to_group(clock_qei0, 0);
8000482a:	4581                	li	a1,0
8000482c:	015207b7          	lui	a5,0x1520
80004830:	40078513          	addi	a0,a5,1024 # 1520400 <__SHARE_RAM_segment_end__+0x220400>
80004834:	3329                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_qei1, 0);
80004836:	4581                	li	a1,0
80004838:	015307b7          	lui	a5,0x1530
8000483c:	40078513          	addi	a0,a5,1024 # 1530400 <__SHARE_RAM_segment_end__+0x230400>
80004840:	39fd                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_qei2, 0);
80004842:	4581                	li	a1,0
80004844:	015407b7          	lui	a5,0x1540
80004848:	40078513          	addi	a0,a5,1024 # 1540400 <__SHARE_RAM_segment_end__+0x240400>
8000484c:	39cd                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_qei3, 0);
8000484e:	4581                	li	a1,0
80004850:	015507b7          	lui	a5,0x1550
80004854:	40078513          	addi	a0,a5,1024 # 1550400 <__SHARE_RAM_segment_end__+0x250400>
80004858:	31dd                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_qeo0, 0);
8000485a:	4581                	li	a1,0
8000485c:	015607b7          	lui	a5,0x1560
80004860:	40078513          	addi	a0,a5,1024 # 1560400 <__SHARE_RAM_segment_end__+0x260400>
80004864:	39e9                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_qeo1, 0);
80004866:	4581                	li	a1,0
80004868:	015707b7          	lui	a5,0x1570
8000486c:	40078513          	addi	a0,a5,1024 # 1570400 <__SHARE_RAM_segment_end__+0x270400>
80004870:	31f9                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_qeo2, 0);
80004872:	4581                	li	a1,0
80004874:	015807b7          	lui	a5,0x1580
80004878:	40078513          	addi	a0,a5,1024 # 1580400 <__SHARE_RAM_segment_end__+0x280400>
8000487c:	31c9                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_qeo3, 0);
8000487e:	4581                	li	a1,0
80004880:	015907b7          	lui	a5,0x1590
80004884:	40078513          	addi	a0,a5,1024 # 1590400 <__SHARE_RAM_segment_end__+0x290400>
80004888:	395d                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_pwm0, 0);
8000488a:	4581                	li	a1,0
8000488c:	015a07b7          	lui	a5,0x15a0
80004890:	40078513          	addi	a0,a5,1024 # 15a0400 <__SHARE_RAM_segment_end__+0x2a0400>
80004894:	316d                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_pwm1, 0);
80004896:	4581                	li	a1,0
80004898:	015b07b7          	lui	a5,0x15b0
8000489c:	40078513          	addi	a0,a5,1024 # 15b0400 <__SHARE_RAM_segment_end__+0x2b0400>
800048a0:	3979                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_pwm2, 0);
800048a2:	4581                	li	a1,0
800048a4:	015c07b7          	lui	a5,0x15c0
800048a8:	40078513          	addi	a0,a5,1024 # 15c0400 <__SHARE_RAM_segment_end__+0x2c0400>
800048ac:	3949                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_pwm3, 0);
800048ae:	4581                	li	a1,0
800048b0:	015d07b7          	lui	a5,0x15d0
800048b4:	40078513          	addi	a0,a5,1024 # 15d0400 <__SHARE_RAM_segment_end__+0x2d0400>
800048b8:	3159                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_rdc0, 0);
800048ba:	4581                	li	a1,0
800048bc:	015e07b7          	lui	a5,0x15e0
800048c0:	40078513          	addi	a0,a5,1024 # 15e0400 <__SHARE_RAM_segment_end__+0x2e0400>
800048c4:	39ad                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_rdc1, 0);
800048c6:	4581                	li	a1,0
800048c8:	015f07b7          	lui	a5,0x15f0
800048cc:	40078513          	addi	a0,a5,1024 # 15f0400 <__SHARE_RAM_segment_end__+0x2f0400>
800048d0:	31bd                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_plb0, 0);
800048d2:	4581                	li	a1,0
800048d4:	016207b7          	lui	a5,0x1620
800048d8:	40078513          	addi	a0,a5,1024 # 1620400 <__SHARE_RAM_segment_end__+0x320400>
800048dc:	318d                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_sei0, 0);
800048de:	4581                	li	a1,0
800048e0:	016307b7          	lui	a5,0x1630
800048e4:	40078513          	addi	a0,a5,1024 # 1630400 <__SHARE_RAM_segment_end__+0x330400>
800048e8:	3999                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_mtg0, 0);
800048ea:	4581                	li	a1,0
800048ec:	016407b7          	lui	a5,0x1640
800048f0:	40078513          	addi	a0,a5,1024 # 1640400 <__SHARE_RAM_segment_end__+0x340400>
800048f4:	31a9                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_mtg1, 0);
800048f6:	4581                	li	a1,0
800048f8:	016507b7          	lui	a5,0x1650
800048fc:	40078513          	addi	a0,a5,1024 # 1650400 <__SHARE_RAM_segment_end__+0x350400>
80004900:	393d                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_vsc0, 0);
80004902:	4581                	li	a1,0
80004904:	016607b7          	lui	a5,0x1660
80004908:	40078513          	addi	a0,a5,1024 # 1660400 <__SHARE_RAM_segment_end__+0x360400>
8000490c:	390d                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_vsc1, 0);
8000490e:	4581                	li	a1,0
80004910:	016707b7          	lui	a5,0x1670
80004914:	40078513          	addi	a0,a5,1024 # 1670400 <__SHARE_RAM_segment_end__+0x370400>
80004918:	311d                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_clc0, 0);
8000491a:	4581                	li	a1,0
8000491c:	016807b7          	lui	a5,0x1680
80004920:	40078513          	addi	a0,a5,1024 # 1680400 <__SHARE_RAM_segment_end__+0x380400>
80004924:	3929                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_clc1, 0);
80004926:	4581                	li	a1,0
80004928:	016907b7          	lui	a5,0x1690
8000492c:	40078513          	addi	a0,a5,1024 # 1690400 <__SHARE_RAM_segment_end__+0x390400>
80004930:	3139                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_emds, 0);
80004932:	4581                	li	a1,0
80004934:	016a07b7          	lui	a5,0x16a0
80004938:	40078513          	addi	a0,a5,1024 # 16a0400 <__SHARE_RAM_segment_end__+0x3a0400>
8000493c:	3109                	jal	8000453e <clock_add_to_group>
    /* Connect Group0 to CPU0 */
    clock_connect_group_to_cpu(0, 0);
8000493e:	4581                	li	a1,0
80004940:	4501                	li	a0,0
80004942:	445020ef          	jal	80007586 <clock_connect_group_to_cpu>

    /* Add the CPU1 clock to Group1 */
    clock_add_to_group(clock_cpu1, 1);
80004946:	4585                	li	a1,1
80004948:	000807b7          	lui	a5,0x80
8000494c:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80004950:	36fd                	jal	8000453e <clock_add_to_group>
    clock_add_to_group(clock_mchtmr1, 1);
80004952:	4585                	li	a1,1
80004954:	010807b7          	lui	a5,0x1080
80004958:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
8000495c:	36cd                	jal	8000453e <clock_add_to_group>
    /* Connect Group1 to CPU1 */
    clock_connect_group_to_cpu(1, 1);
8000495e:	4585                	li	a1,1
80004960:	4505                	li	a0,1
80004962:	425020ef          	jal	80007586 <clock_connect_group_to_cpu>

    /* Bump up DCDC voltage to 1275mv */
    pcfg_dcdc_set_voltage(HPM_PCFG, 1275);
80004966:	4fb00593          	li	a1,1275
8000496a:	f4104537          	lui	a0,0xf4104
8000496e:	3e6040ef          	jal	80008d54 <pcfg_dcdc_set_voltage>
    pcfg_dcdc_switch_to_dcm_mode(HPM_PCFG);
80004972:	f4104537          	lui	a0,0xf4104
80004976:	1c9000ef          	jal	8000533e <pcfg_dcdc_switch_to_dcm_mode>

    /* Set CPU clock to 600MHz */
    clock_set_source_divider(clock_cpu0, clk_src_pll0_clk0, 1);
8000497a:	4605                	li	a2,1
8000497c:	4585                	li	a1,1
8000497e:	4501                	li	a0,0
80004980:	323020ef          	jal	800074a2 <clock_set_source_divider>
    clock_set_source_divider(clock_cpu1, clk_src_pll0_clk0, 1);
80004984:	4605                	li	a2,1
80004986:	4585                	li	a1,1
80004988:	000807b7          	lui	a5,0x80
8000498c:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80004990:	313020ef          	jal	800074a2 <clock_set_source_divider>

    /* Configure mchtmr to 24MHz */
    clock_set_source_divider(clock_mchtmr0, clk_src_osc24m, 1);
80004994:	4605                	li	a2,1
80004996:	4581                	li	a1,0
80004998:	010607b7          	lui	a5,0x1060
8000499c:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
800049a0:	303020ef          	jal	800074a2 <clock_set_source_divider>
    clock_set_source_divider(clock_mchtmr1, clk_src_osc24m, 1);
800049a4:	4605                	li	a2,1
800049a6:	4581                	li	a1,0
800049a8:	010807b7          	lui	a5,0x1080
800049ac:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
800049b0:	2f3020ef          	jal	800074a2 <clock_set_source_divider>

    clock_update_core_clock();
800049b4:	3999                	jal	8000460a <clock_update_core_clock>
}
800049b6:	0001                	nop
800049b8:	40f2                	lw	ra,28(sp)
800049ba:	6105                	addi	sp,sp,32
800049bc:	8082                	ret

Disassembly of section .text.board_init_adc_clock:

800049be <board_init_adc_clock>:
{
    init_adc16_pins();
}

uint32_t board_init_adc_clock(void *ptr, bool clk_src_bus)  /* motor system should be use clk_adc_src_ahb0 */
{
800049be:	7179                	addi	sp,sp,-48
800049c0:	d606                	sw	ra,44(sp)
800049c2:	c62a                	sw	a0,12(sp)
800049c4:	87ae                	mv	a5,a1
800049c6:	00f105a3          	sb	a5,11(sp)
    uint32_t freq = 0;
800049ca:	ce02                	sw	zero,28(sp)

    if (ptr == (void *)HPM_ADC0) {
800049cc:	4732                	lw	a4,12(sp)
800049ce:	f01007b7          	lui	a5,0xf0100
800049d2:	04f71763          	bne	a4,a5,80004a20 <.L159>
        clock_add_to_group(clock_adc0, 0);
800049d6:	4581                	li	a1,0
800049d8:	013d07b7          	lui	a5,0x13d0
800049dc:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
800049e0:	3eb9                	jal	8000453e <clock_add_to_group>
        if (clk_src_bus) {
800049e2:	00b14783          	lbu	a5,11(sp)
800049e6:	cb81                	beqz	a5,800049f6 <.L160>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc0, clk_adc_src_ahb0);
800049e8:	45c5                	li	a1,17
800049ea:	013d07b7          	lui	a5,0x13d0
800049ee:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
800049f2:	3c7d                	jal	800044b0 <clock_set_adc_source>
800049f4:	a831                	j	80004a10 <.L161>

800049f6 <.L160>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc0, clk_adc_src_ana0);
800049f6:	45c1                	li	a1,16
800049f8:	013d07b7          	lui	a5,0x13d0
800049fc:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004a00:	3c45                	jal	800044b0 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004a02:	4611                	li	a2,4
80004a04:	458d                	li	a1,3
80004a06:	77c1                	lui	a5,0xffff0
80004a08:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004a0c:	297020ef          	jal	800074a2 <clock_set_source_divider>

80004a10 <.L161>:
        }
        freq = clock_get_frequency(clock_adc0);
80004a10:	013d07b7          	lui	a5,0x13d0
80004a14:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004a18:	0cd020ef          	jal	800072e4 <clock_get_frequency>
80004a1c:	ce2a                	sw	a0,28(sp)
80004a1e:	a8f5                	j	80004b1a <.L162>

80004a20 <.L159>:
    } else if (ptr == (void *)HPM_ADC1) {
80004a20:	4732                	lw	a4,12(sp)
80004a22:	f01047b7          	lui	a5,0xf0104
80004a26:	04f71763          	bne	a4,a5,80004a74 <.L163>
        clock_add_to_group(clock_adc1, 0);
80004a2a:	4581                	li	a1,0
80004a2c:	013e07b7          	lui	a5,0x13e0
80004a30:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004a34:	3629                	jal	8000453e <clock_add_to_group>
        if (clk_src_bus) {
80004a36:	00b14783          	lbu	a5,11(sp)
80004a3a:	cb81                	beqz	a5,80004a4a <.L164>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc1, clk_adc_src_ahb0);
80004a3c:	45c5                	li	a1,17
80004a3e:	013e07b7          	lui	a5,0x13e0
80004a42:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004a46:	34ad                	jal	800044b0 <clock_set_adc_source>
80004a48:	a831                	j	80004a64 <.L165>

80004a4a <.L164>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc1, clk_adc_src_ana1);
80004a4a:	45c1                	li	a1,16
80004a4c:	013e07b7          	lui	a5,0x13e0
80004a50:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004a54:	3cb1                	jal	800044b0 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004a56:	4611                	li	a2,4
80004a58:	458d                	li	a1,3
80004a5a:	77c1                	lui	a5,0xffff0
80004a5c:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004a60:	243020ef          	jal	800074a2 <clock_set_source_divider>

80004a64 <.L165>:
        }
        freq = clock_get_frequency(clock_adc1);
80004a64:	013e07b7          	lui	a5,0x13e0
80004a68:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004a6c:	079020ef          	jal	800072e4 <clock_get_frequency>
80004a70:	ce2a                	sw	a0,28(sp)
80004a72:	a065                	j	80004b1a <.L162>

80004a74 <.L163>:
    } else if (ptr == (void *)HPM_ADC2) {
80004a74:	4732                	lw	a4,12(sp)
80004a76:	f01087b7          	lui	a5,0xf0108
80004a7a:	04f71763          	bne	a4,a5,80004ac8 <.L166>
        clock_add_to_group(clock_adc2, 0);
80004a7e:	4581                	li	a1,0
80004a80:	013f07b7          	lui	a5,0x13f0
80004a84:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004a88:	3c5d                	jal	8000453e <clock_add_to_group>
        if (clk_src_bus) {
80004a8a:	00b14783          	lbu	a5,11(sp)
80004a8e:	cb81                	beqz	a5,80004a9e <.L167>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc2, clk_adc_src_ahb0);
80004a90:	45c5                	li	a1,17
80004a92:	013f07b7          	lui	a5,0x13f0
80004a96:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004a9a:	3c19                	jal	800044b0 <clock_set_adc_source>
80004a9c:	a831                	j	80004ab8 <.L168>

80004a9e <.L167>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc2, clk_adc_src_ana2);
80004a9e:	45c1                	li	a1,16
80004aa0:	013f07b7          	lui	a5,0x13f0
80004aa4:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004aa8:	3421                	jal	800044b0 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004aaa:	4611                	li	a2,4
80004aac:	458d                	li	a1,3
80004aae:	77c1                	lui	a5,0xffff0
80004ab0:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004ab4:	1ef020ef          	jal	800074a2 <clock_set_source_divider>

80004ab8 <.L168>:
        }
        freq = clock_get_frequency(clock_adc2);
80004ab8:	013f07b7          	lui	a5,0x13f0
80004abc:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004ac0:	025020ef          	jal	800072e4 <clock_get_frequency>
80004ac4:	ce2a                	sw	a0,28(sp)
80004ac6:	a891                	j	80004b1a <.L162>

80004ac8 <.L166>:
    } else if (ptr == (void *)HPM_ADC3) {
80004ac8:	4732                	lw	a4,12(sp)
80004aca:	f010c7b7          	lui	a5,0xf010c
80004ace:	04f71663          	bne	a4,a5,80004b1a <.L162>
        clock_add_to_group(clock_adc3, 0);
80004ad2:	4581                	li	a1,0
80004ad4:	014007b7          	lui	a5,0x1400
80004ad8:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004adc:	348d                	jal	8000453e <clock_add_to_group>
        if (clk_src_bus) {
80004ade:	00b14783          	lbu	a5,11(sp)
80004ae2:	cb81                	beqz	a5,80004af2 <.L169>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc3, clk_adc_src_ahb0);
80004ae4:	45c5                	li	a1,17
80004ae6:	014007b7          	lui	a5,0x1400
80004aea:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004aee:	32c9                	jal	800044b0 <clock_set_adc_source>
80004af0:	a831                	j	80004b0c <.L170>

80004af2 <.L169>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc3, clk_adc_src_ana3);
80004af2:	45c1                	li	a1,16
80004af4:	014007b7          	lui	a5,0x1400
80004af8:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004afc:	3a55                	jal	800044b0 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004afe:	4611                	li	a2,4
80004b00:	458d                	li	a1,3
80004b02:	77c1                	lui	a5,0xffff0
80004b04:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004b08:	19b020ef          	jal	800074a2 <clock_set_source_divider>

80004b0c <.L170>:
        }
        freq = clock_get_frequency(clock_adc3);
80004b0c:	014007b7          	lui	a5,0x1400
80004b10:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004b14:	7d0020ef          	jal	800072e4 <clock_get_frequency>
80004b18:	ce2a                	sw	a0,28(sp)

80004b1a <.L162>:
    } else {
        ;
    }

    return freq;
80004b1a:	47f2                	lw	a5,28(sp)
}
80004b1c:	853e                	mv	a0,a5
80004b1e:	50b2                	lw	ra,44(sp)
80004b20:	6145                	addi	sp,sp,48
80004b22:	8082                	ret

Disassembly of section .text.uart_init:

80004b24 <uart_init>:
    }
    return false;
}

hpm_stat_t uart_init(UART_Type *ptr, uart_config_t *config)
{
80004b24:	7179                	addi	sp,sp,-48
80004b26:	d606                	sw	ra,44(sp)
80004b28:	c62a                	sw	a0,12(sp)
80004b2a:	c42e                	sw	a1,8(sp)
    uint32_t tmp;
    uint8_t osc;
    uint16_t div;

    /* disable all interrupts */
    ptr->IER = 0;
80004b2c:	47b2                	lw	a5,12(sp)
80004b2e:	0207a223          	sw	zero,36(a5)
    /* Set DLAB to 1 */
    ptr->LCR |= UART_LCR_DLAB_MASK;
80004b32:	47b2                	lw	a5,12(sp)
80004b34:	57dc                	lw	a5,44(a5)
80004b36:	0807e713          	ori	a4,a5,128
80004b3a:	47b2                	lw	a5,12(sp)
80004b3c:	d7d8                	sw	a4,44(a5)

    if (!uart_calculate_baudrate(config->src_freq_in_hz, config->baudrate, &div, &osc)) {
80004b3e:	47a2                	lw	a5,8(sp)
80004b40:	4398                	lw	a4,0(a5)
80004b42:	47a2                	lw	a5,8(sp)
80004b44:	43dc                	lw	a5,4(a5)
80004b46:	01b10693          	addi	a3,sp,27
80004b4a:	0830                	addi	a2,sp,24
80004b4c:	85be                	mv	a1,a5
80004b4e:	853a                	mv	a0,a4
80004b50:	1ac030ef          	jal	80007cfc <uart_calculate_baudrate>
80004b54:	87aa                	mv	a5,a0
80004b56:	0017c793          	xori	a5,a5,1
80004b5a:	0ff7f793          	zext.b	a5,a5
80004b5e:	c781                	beqz	a5,80004b66 <.L27>
        return status_uart_no_suitable_baudrate_parameter_found;
80004b60:	3e900793          	li	a5,1001
80004b64:	a251                	j	80004ce8 <.L44>

80004b66 <.L27>:
    }
    ptr->OSCR = (ptr->OSCR & ~UART_OSCR_OSC_MASK)
80004b66:	47b2                	lw	a5,12(sp)
80004b68:	4bdc                	lw	a5,20(a5)
80004b6a:	fe07f713          	andi	a4,a5,-32
        | UART_OSCR_OSC_SET(osc);
80004b6e:	01b14783          	lbu	a5,27(sp)
80004b72:	8bfd                	andi	a5,a5,31
80004b74:	8f5d                	or	a4,a4,a5
    ptr->OSCR = (ptr->OSCR & ~UART_OSCR_OSC_MASK)
80004b76:	47b2                	lw	a5,12(sp)
80004b78:	cbd8                	sw	a4,20(a5)
    ptr->DLL = UART_DLL_DLL_SET(div >> 0);
80004b7a:	01815783          	lhu	a5,24(sp)
80004b7e:	0ff7f713          	zext.b	a4,a5
80004b82:	47b2                	lw	a5,12(sp)
80004b84:	d398                	sw	a4,32(a5)
    ptr->DLM = UART_DLM_DLM_SET(div >> 8);
80004b86:	01815783          	lhu	a5,24(sp)
80004b8a:	83a1                	srli	a5,a5,0x8
80004b8c:	0807c7b3          	zext.h	a5,a5
80004b90:	0ff7f713          	zext.b	a4,a5
80004b94:	47b2                	lw	a5,12(sp)
80004b96:	d3d8                	sw	a4,36(a5)

    /* DLAB bit needs to be cleared once baudrate is configured */
    tmp = ptr->LCR & (~UART_LCR_DLAB_MASK);
80004b98:	47b2                	lw	a5,12(sp)
80004b9a:	57dc                	lw	a5,44(a5)
80004b9c:	f7f7f793          	andi	a5,a5,-129
80004ba0:	ce3e                	sw	a5,28(sp)

    tmp &= ~(UART_LCR_SPS_MASK | UART_LCR_EPS_MASK | UART_LCR_PEN_MASK);
80004ba2:	47f2                	lw	a5,28(sp)
80004ba4:	fc77f793          	andi	a5,a5,-57
80004ba8:	ce3e                	sw	a5,28(sp)
    switch (config->parity) {
80004baa:	47a2                	lw	a5,8(sp)
80004bac:	00a7c783          	lbu	a5,10(a5)
80004bb0:	4711                	li	a4,4
80004bb2:	02f76d63          	bltu	a4,a5,80004bec <.L29>
80004bb6:	00279713          	slli	a4,a5,0x2
80004bba:	9bc18793          	addi	a5,gp,-1604 # 80003254 <.L31>
80004bbe:	97ba                	add	a5,a5,a4
80004bc0:	439c                	lw	a5,0(a5)
80004bc2:	8782                	jr	a5

80004bc4 <.L34>:
    case parity_none:
        break;
    case parity_odd:
        tmp |= UART_LCR_PEN_MASK;
80004bc4:	47f2                	lw	a5,28(sp)
80004bc6:	0087e793          	ori	a5,a5,8
80004bca:	ce3e                	sw	a5,28(sp)
        break;
80004bcc:	a01d                	j	80004bf2 <.L36>

80004bce <.L33>:
    case parity_even:
        tmp |= UART_LCR_PEN_MASK | UART_LCR_EPS_MASK;
80004bce:	47f2                	lw	a5,28(sp)
80004bd0:	0187e793          	ori	a5,a5,24
80004bd4:	ce3e                	sw	a5,28(sp)
        break;
80004bd6:	a831                	j	80004bf2 <.L36>

80004bd8 <.L32>:
    case parity_always_1:
        tmp |= UART_LCR_PEN_MASK | UART_LCR_SPS_MASK;
80004bd8:	47f2                	lw	a5,28(sp)
80004bda:	0287e793          	ori	a5,a5,40
80004bde:	ce3e                	sw	a5,28(sp)
        break;
80004be0:	a809                	j	80004bf2 <.L36>

80004be2 <.L30>:
    case parity_always_0:
        tmp |= UART_LCR_EPS_MASK | UART_LCR_PEN_MASK
80004be2:	47f2                	lw	a5,28(sp)
80004be4:	0387e793          	ori	a5,a5,56
80004be8:	ce3e                	sw	a5,28(sp)
            | UART_LCR_SPS_MASK;
        break;
80004bea:	a021                	j	80004bf2 <.L36>

80004bec <.L29>:
    default:
        /* invalid configuration */
        return status_invalid_argument;
80004bec:	4789                	li	a5,2
80004bee:	a8ed                	j	80004ce8 <.L44>

80004bf0 <.L45>:
        break;
80004bf0:	0001                	nop

80004bf2 <.L36>:
    }

    tmp &= ~(UART_LCR_STB_MASK | UART_LCR_WLS_MASK);
80004bf2:	47f2                	lw	a5,28(sp)
80004bf4:	9be1                	andi	a5,a5,-8
80004bf6:	ce3e                	sw	a5,28(sp)
    switch (config->num_of_stop_bits) {
80004bf8:	47a2                	lw	a5,8(sp)
80004bfa:	0087c783          	lbu	a5,8(a5)
80004bfe:	4709                	li	a4,2
80004c00:	00e78e63          	beq	a5,a4,80004c1c <.L37>
80004c04:	4709                	li	a4,2
80004c06:	02f74663          	blt	a4,a5,80004c32 <.L38>
80004c0a:	c795                	beqz	a5,80004c36 <.L46>
80004c0c:	4705                	li	a4,1
80004c0e:	02e79263          	bne	a5,a4,80004c32 <.L38>
    case stop_bits_1:
        break;
    case stop_bits_1_5:
        tmp |= UART_LCR_STB_MASK;
80004c12:	47f2                	lw	a5,28(sp)
80004c14:	0047e793          	ori	a5,a5,4
80004c18:	ce3e                	sw	a5,28(sp)
        break;
80004c1a:	a839                	j	80004c38 <.L41>

80004c1c <.L37>:
    case stop_bits_2:
        if (config->word_length < word_length_6_bits) {
80004c1c:	47a2                	lw	a5,8(sp)
80004c1e:	0097c783          	lbu	a5,9(a5)
80004c22:	e399                	bnez	a5,80004c28 <.L42>
            /* invalid configuration */
            return status_invalid_argument;
80004c24:	4789                	li	a5,2
80004c26:	a0c9                	j	80004ce8 <.L44>

80004c28 <.L42>:
        }
        tmp |= UART_LCR_STB_MASK;
80004c28:	47f2                	lw	a5,28(sp)
80004c2a:	0047e793          	ori	a5,a5,4
80004c2e:	ce3e                	sw	a5,28(sp)
        break;
80004c30:	a021                	j	80004c38 <.L41>

80004c32 <.L38>:
    default:
        /* invalid configuration */
        return status_invalid_argument;
80004c32:	4789                	li	a5,2
80004c34:	a855                	j	80004ce8 <.L44>

80004c36 <.L46>:
        break;
80004c36:	0001                	nop

80004c38 <.L41>:
    }

    ptr->LCR = tmp | UART_LCR_WLS_SET(config->word_length);
80004c38:	47a2                	lw	a5,8(sp)
80004c3a:	0097c783          	lbu	a5,9(a5)
80004c3e:	0037f713          	andi	a4,a5,3
80004c42:	47f2                	lw	a5,28(sp)
80004c44:	8f5d                	or	a4,a4,a5
80004c46:	47b2                	lw	a5,12(sp)
80004c48:	d7d8                	sw	a4,44(a5)

#if defined(HPM_IP_FEATURE_UART_FINE_FIFO_THRLD) && (HPM_IP_FEATURE_UART_FINE_FIFO_THRLD == 1)
    /* reset TX and RX fifo */
    ptr->FCRR = UART_FCRR_TFIFORST_MASK | UART_FCRR_RFIFORST_MASK;
80004c4a:	47b2                	lw	a5,12(sp)
80004c4c:	4719                	li	a4,6
80004c4e:	cf98                	sw	a4,24(a5)
    /* Enable FIFO */
    ptr->FCRR = UART_FCRR_FIFOT4EN_MASK
        | UART_FCRR_FIFOE_SET(config->fifo_enable)
80004c50:	47a2                	lw	a5,8(sp)
80004c52:	00e7c783          	lbu	a5,14(a5)
80004c56:	86be                	mv	a3,a5
        | UART_FCRR_TFIFOT4_SET(config->tx_fifo_level)
80004c58:	47a2                	lw	a5,8(sp)
80004c5a:	00b7c783          	lbu	a5,11(a5)
80004c5e:	01079713          	slli	a4,a5,0x10
80004c62:	001f07b7          	lui	a5,0x1f0
80004c66:	8ff9                	and	a5,a5,a4
80004c68:	00f6e733          	or	a4,a3,a5
        | UART_FCRR_RFIFOT4_SET(config->rx_fifo_level)
80004c6c:	47a2                	lw	a5,8(sp)
80004c6e:	00c7c783          	lbu	a5,12(a5) # 1f000c <__AXI_SRAM_segment_size__+0x17000c>
80004c72:	00879693          	slli	a3,a5,0x8
80004c76:	6789                	lui	a5,0x2
80004c78:	f0078793          	addi	a5,a5,-256 # 1f00 <__NOR_CFG_OPTION_segment_size__+0x1300>
80004c7c:	8ff5                	and	a5,a5,a3
80004c7e:	8f5d                	or	a4,a4,a5
#if defined(HPM_IP_FEATURE_UART_DISABLE_DMA_TIMEOUT) && (HPM_IP_FEATURE_UART_DISABLE_DMA_TIMEOUT == 1)
        | UART_FCRR_TMOUT_RXDMA_DIS_MASK /**< disable RX timeout trigger dma */
#endif
        | UART_FCRR_DMAE_SET(config->dma_enable);
80004c80:	47a2                	lw	a5,8(sp)
80004c82:	00d7c783          	lbu	a5,13(a5)
80004c86:	078e                	slli	a5,a5,0x3
80004c88:	8ba1                	andi	a5,a5,8
80004c8a:	8f5d                	or	a4,a4,a5
80004c8c:	008007b7          	lui	a5,0x800
80004c90:	8f5d                	or	a4,a4,a5
    ptr->FCRR = UART_FCRR_FIFOT4EN_MASK
80004c92:	47b2                	lw	a5,12(sp)
80004c94:	cf98                	sw	a4,24(a5)
    ptr->FCR = tmp;
    /* store FCR register value */
    ptr->GPR = tmp;
#endif

    uart_modem_config(ptr, &config->modem_config);
80004c96:	47a2                	lw	a5,8(sp)
80004c98:	07bd                	addi	a5,a5,15 # 80000f <__DLM_segment_end__+0x5c000f>
80004c9a:	85be                	mv	a1,a5
80004c9c:	4532                	lw	a0,12(sp)
80004c9e:	75b020ef          	jal	80007bf8 <uart_modem_config>

#if defined(HPM_IP_FEATURE_UART_RX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_RX_IDLE_DETECT == 1)
    uart_init_rxline_idle_detection(ptr, config->rxidle_config);
80004ca2:	47a2                	lw	a5,8(sp)
80004ca4:	0127d703          	lhu	a4,18(a5)
80004ca8:	0147d783          	lhu	a5,20(a5)
80004cac:	07c2                	slli	a5,a5,0x10
80004cae:	8fd9                	or	a5,a5,a4
80004cb0:	873e                	mv	a4,a5
80004cb2:	85ba                	mv	a1,a4
80004cb4:	4532                	lw	a0,12(sp)
80004cb6:	2ea030ef          	jal	80007fa0 <uart_init_rxline_idle_detection>
#endif

#if defined(HPM_IP_FEATURE_UART_TX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_TX_IDLE_DETECT == 1)
    uart_init_txline_idle_detection(ptr, config->txidle_config);
80004cba:	47a2                	lw	a5,8(sp)
80004cbc:	0167d703          	lhu	a4,22(a5)
80004cc0:	0187d783          	lhu	a5,24(a5)
80004cc4:	07c2                	slli	a5,a5,0x10
80004cc6:	8fd9                	or	a5,a5,a4
80004cc8:	873e                	mv	a4,a5
80004cca:	85ba                	mv	a1,a4
80004ccc:	4532                	lw	a0,12(sp)
80004cce:	2885                	jal	80004d3e <uart_init_txline_idle_detection>
#endif

#if defined(HPM_IP_FEATURE_UART_RX_EN) && (HPM_IP_FEATURE_UART_RX_EN == 1)
    if (config->rx_enable) {
80004cd0:	47a2                	lw	a5,8(sp)
80004cd2:	01a7c783          	lbu	a5,26(a5)
80004cd6:	cb81                	beqz	a5,80004ce6 <.L43>
        ptr->IDLE_CFG |= UART_IDLE_CFG_RXEN_MASK;
80004cd8:	47b2                	lw	a5,12(sp)
80004cda:	43d8                	lw	a4,4(a5)
80004cdc:	28b01793          	bseti	a5,zero,0xb
80004ce0:	8f5d                	or	a4,a4,a5
80004ce2:	47b2                	lw	a5,12(sp)
80004ce4:	c3d8                	sw	a4,4(a5)

80004ce6 <.L43>:
    }
#endif
    return status_success;
80004ce6:	4781                	li	a5,0

80004ce8 <.L44>:
}
80004ce8:	853e                	mv	a0,a5
80004cea:	50b2                	lw	ra,44(sp)
80004cec:	6145                	addi	sp,sp,48
80004cee:	8082                	ret

Disassembly of section .text.uart_send_byte:

80004cf0 <uart_send_byte>:

    return status_success;
}

hpm_stat_t uart_send_byte(UART_Type *ptr, uint8_t c)
{
80004cf0:	1101                	addi	sp,sp,-32
80004cf2:	c62a                	sw	a0,12(sp)
80004cf4:	87ae                	mv	a5,a1
80004cf6:	00f105a3          	sb	a5,11(sp)
    uint32_t retry = 0;
80004cfa:	ce02                	sw	zero,28(sp)

    while (!(ptr->LSR & UART_LSR_THRE_MASK)) {
80004cfc:	a811                	j	80004d10 <.L52>

80004cfe <.L55>:
        if (retry > HPM_UART_DRV_RETRY_COUNT) {
80004cfe:	4772                	lw	a4,28(sp)
80004d00:	6785                	lui	a5,0x1
80004d02:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80004d06:	00e7eb63          	bltu	a5,a4,80004d1c <.L58>
            break;
        }
        retry++;
80004d0a:	47f2                	lw	a5,28(sp)
80004d0c:	0785                	addi	a5,a5,1
80004d0e:	ce3e                	sw	a5,28(sp)

80004d10 <.L52>:
    while (!(ptr->LSR & UART_LSR_THRE_MASK)) {
80004d10:	47b2                	lw	a5,12(sp)
80004d12:	5bdc                	lw	a5,52(a5)
80004d14:	0207f793          	andi	a5,a5,32
80004d18:	d3fd                	beqz	a5,80004cfe <.L55>
80004d1a:	a011                	j	80004d1e <.L54>

80004d1c <.L58>:
            break;
80004d1c:	0001                	nop

80004d1e <.L54>:
    }

    if (retry > HPM_UART_DRV_RETRY_COUNT) {
80004d1e:	4772                	lw	a4,28(sp)
80004d20:	6785                	lui	a5,0x1
80004d22:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80004d26:	00e7f463          	bgeu	a5,a4,80004d2e <.L56>
        return status_timeout;
80004d2a:	478d                	li	a5,3
80004d2c:	a031                	j	80004d38 <.L57>

80004d2e <.L56>:
    }

    ptr->THR = UART_THR_THR_SET(c);
80004d2e:	00b14703          	lbu	a4,11(sp)
80004d32:	47b2                	lw	a5,12(sp)
80004d34:	d398                	sw	a4,32(a5)
    return status_success;
80004d36:	4781                	li	a5,0

80004d38 <.L57>:
}
80004d38:	853e                	mv	a0,a5
80004d3a:	6105                	addi	sp,sp,32
80004d3c:	8082                	ret

Disassembly of section .text.uart_init_txline_idle_detection:

80004d3e <uart_init_txline_idle_detection>:
}
#endif

#if defined(HPM_IP_FEATURE_UART_TX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_TX_IDLE_DETECT == 1)
hpm_stat_t uart_init_txline_idle_detection(UART_Type *ptr, uart_rxline_idle_config_t txidle_config)
{
80004d3e:	1101                	addi	sp,sp,-32
80004d40:	ce06                	sw	ra,28(sp)
80004d42:	c62a                	sw	a0,12(sp)
80004d44:	c42e                	sw	a1,8(sp)
    ptr->IDLE_CFG &= ~(UART_IDLE_CFG_TX_IDLE_EN_MASK
80004d46:	47b2                	lw	a5,12(sp)
80004d48:	43d8                	lw	a4,4(a5)
80004d4a:	fc0107b7          	lui	a5,0xfc010
80004d4e:	17fd                	addi	a5,a5,-1 # fc00ffff <__AHB_SRAM_segment_end__+0xbe07fff>
80004d50:	8f7d                	and	a4,a4,a5
80004d52:	47b2                	lw	a5,12(sp)
80004d54:	c3d8                	sw	a4,4(a5)
                    | UART_IDLE_CFG_TX_IDLE_THR_MASK
                    | UART_IDLE_CFG_TX_IDLE_COND_MASK);
    ptr->IDLE_CFG |= UART_IDLE_CFG_TX_IDLE_EN_SET(txidle_config.detect_enable)
80004d56:	47b2                	lw	a5,12(sp)
80004d58:	43d8                	lw	a4,4(a5)
80004d5a:	00814783          	lbu	a5,8(sp)
80004d5e:	01879693          	slli	a3,a5,0x18
80004d62:	010007b7          	lui	a5,0x1000
80004d66:	8efd                	and	a3,a3,a5
                    | UART_IDLE_CFG_TX_IDLE_THR_SET(txidle_config.threshold)
80004d68:	00b14783          	lbu	a5,11(sp)
80004d6c:	01079613          	slli	a2,a5,0x10
80004d70:	00ff07b7          	lui	a5,0xff0
80004d74:	8ff1                	and	a5,a5,a2
80004d76:	8edd                	or	a3,a3,a5
                    | UART_IDLE_CFG_TX_IDLE_COND_SET(txidle_config.idle_cond);
80004d78:	00a14783          	lbu	a5,10(sp)
80004d7c:	01979613          	slli	a2,a5,0x19
80004d80:	020007b7          	lui	a5,0x2000
80004d84:	8ff1                	and	a5,a5,a2
80004d86:	8fd5                	or	a5,a5,a3
    ptr->IDLE_CFG |= UART_IDLE_CFG_TX_IDLE_EN_SET(txidle_config.detect_enable)
80004d88:	8f5d                	or	a4,a4,a5
80004d8a:	47b2                	lw	a5,12(sp)
80004d8c:	c3d8                	sw	a4,4(a5)

    if (txidle_config.detect_irq_enable) {
80004d8e:	00914783          	lbu	a5,9(sp)
80004d92:	c799                	beqz	a5,80004da0 <.L97>
        uart_enable_irq(ptr, uart_intr_tx_line_idle);
80004d94:	400005b7          	lui	a1,0x40000
80004d98:	4532                	lw	a0,12(sp)
80004d9a:	6b7020ef          	jal	80007c50 <uart_enable_irq>
80004d9e:	a031                	j	80004daa <.L98>

80004da0 <.L97>:
    } else {
        uart_disable_irq(ptr, uart_intr_tx_line_idle);
80004da0:	400005b7          	lui	a1,0x40000
80004da4:	4532                	lw	a0,12(sp)
80004da6:	68f020ef          	jal	80007c34 <uart_disable_irq>

80004daa <.L98>:
    }

    return status_success;
80004daa:	4781                	li	a5,0
}
80004dac:	853e                	mv	a0,a5
80004dae:	40f2                	lw	ra,28(sp)
80004db0:	6105                	addi	sp,sp,32
80004db2:	8082                	ret

Disassembly of section .text.read_pmp_cfg:

80004db4 <read_pmp_cfg>:

#define PMP_ENTRY_MAX 16
#define PMA_ENTRY_MAX 16

uint32_t read_pmp_cfg(uint32_t idx)
{
80004db4:	7179                	addi	sp,sp,-48
80004db6:	c62a                	sw	a0,12(sp)
    uint32_t pmp_cfg = 0;
80004db8:	d602                	sw	zero,44(sp)
    switch (idx) {
80004dba:	4732                	lw	a4,12(sp)
80004dbc:	478d                	li	a5,3
80004dbe:	04f70763          	beq	a4,a5,80004e0c <.L2>
80004dc2:	4732                	lw	a4,12(sp)
80004dc4:	478d                	li	a5,3
80004dc6:	04e7e963          	bltu	a5,a4,80004e18 <.L9>
80004dca:	4732                	lw	a4,12(sp)
80004dcc:	4789                	li	a5,2
80004dce:	02f70963          	beq	a4,a5,80004e00 <.L4>
80004dd2:	4732                	lw	a4,12(sp)
80004dd4:	4789                	li	a5,2
80004dd6:	04e7e163          	bltu	a5,a4,80004e18 <.L9>
80004dda:	47b2                	lw	a5,12(sp)
80004ddc:	c791                	beqz	a5,80004de8 <.L5>
80004dde:	4732                	lw	a4,12(sp)
80004de0:	4785                	li	a5,1
80004de2:	00f70963          	beq	a4,a5,80004df4 <.L6>
    case 3:
        pmp_cfg = read_csr(CSR_PMPCFG3);
        break;
    default:
        /* Do nothing */
        break;
80004de6:	a80d                	j	80004e18 <.L9>

80004de8 <.L5>:
        pmp_cfg = read_csr(CSR_PMPCFG0);
80004de8:	3a0027f3          	csrr	a5,pmpcfg0
80004dec:	ce3e                	sw	a5,28(sp)
80004dee:	47f2                	lw	a5,28(sp)

80004df0 <.LBE2>:
80004df0:	d63e                	sw	a5,44(sp)
        break;
80004df2:	a025                	j	80004e1a <.L7>

80004df4 <.L6>:
        pmp_cfg = read_csr(CSR_PMPCFG1);
80004df4:	3a1027f3          	csrr	a5,pmpcfg1
80004df8:	d03e                	sw	a5,32(sp)
80004dfa:	5782                	lw	a5,32(sp)

80004dfc <.LBE3>:
80004dfc:	d63e                	sw	a5,44(sp)
        break;
80004dfe:	a831                	j	80004e1a <.L7>

80004e00 <.L4>:
        pmp_cfg = read_csr(CSR_PMPCFG2);
80004e00:	3a2027f3          	csrr	a5,pmpcfg2
80004e04:	d23e                	sw	a5,36(sp)
80004e06:	5792                	lw	a5,36(sp)

80004e08 <.LBE4>:
80004e08:	d63e                	sw	a5,44(sp)
        break;
80004e0a:	a801                	j	80004e1a <.L7>

80004e0c <.L2>:
        pmp_cfg = read_csr(CSR_PMPCFG3);
80004e0c:	3a3027f3          	csrr	a5,pmpcfg3
80004e10:	d43e                	sw	a5,40(sp)
80004e12:	57a2                	lw	a5,40(sp)

80004e14 <.LBE5>:
80004e14:	d63e                	sw	a5,44(sp)
        break;
80004e16:	a011                	j	80004e1a <.L7>

80004e18 <.L9>:
        break;
80004e18:	0001                	nop

80004e1a <.L7>:
    }
    return pmp_cfg;
80004e1a:	57b2                	lw	a5,44(sp)
}
80004e1c:	853e                	mv	a0,a5
80004e1e:	6145                	addi	sp,sp,48
80004e20:	8082                	ret

Disassembly of section .text.write_pmp_addr:

80004e22 <write_pmp_addr>:
        break;
    }
}

void write_pmp_addr(uint32_t value, uint32_t idx)
{
80004e22:	1141                	addi	sp,sp,-16
80004e24:	c62a                	sw	a0,12(sp)
80004e26:	c42e                	sw	a1,8(sp)
    switch (idx) {
80004e28:	4722                	lw	a4,8(sp)
80004e2a:	47bd                	li	a5,15
80004e2c:	08e7ea63          	bltu	a5,a4,80004ec0 <.L38>
80004e30:	47a2                	lw	a5,8(sp)
80004e32:	00279713          	slli	a4,a5,0x2
80004e36:	9d018793          	addi	a5,gp,-1584 # 80003268 <.L21>
80004e3a:	97ba                	add	a5,a5,a4
80004e3c:	439c                	lw	a5,0(a5)
80004e3e:	8782                	jr	a5

80004e40 <.L36>:
    case 0:
        write_csr(CSR_PMPADDR0, value);
80004e40:	47b2                	lw	a5,12(sp)
80004e42:	3b079073          	csrw	pmpaddr0,a5
        break;
80004e46:	a8b5                	j	80004ec2 <.L37>

80004e48 <.L35>:
    case 1:
        write_csr(CSR_PMPADDR1, value);
80004e48:	47b2                	lw	a5,12(sp)
80004e4a:	3b179073          	csrw	pmpaddr1,a5
        break;
80004e4e:	a895                	j	80004ec2 <.L37>

80004e50 <.L34>:
    case 2:
        write_csr(CSR_PMPADDR2, value);
80004e50:	47b2                	lw	a5,12(sp)
80004e52:	3b279073          	csrw	pmpaddr2,a5
        break;
80004e56:	a0b5                	j	80004ec2 <.L37>

80004e58 <.L33>:
    case 3:
        write_csr(CSR_PMPADDR3, value);
80004e58:	47b2                	lw	a5,12(sp)
80004e5a:	3b379073          	csrw	pmpaddr3,a5
        break;
80004e5e:	a095                	j	80004ec2 <.L37>

80004e60 <.L32>:
    case 4:
        write_csr(CSR_PMPADDR4, value);
80004e60:	47b2                	lw	a5,12(sp)
80004e62:	3b479073          	csrw	pmpaddr4,a5
        break;
80004e66:	a8b1                	j	80004ec2 <.L37>

80004e68 <.L31>:
    case 5:
        write_csr(CSR_PMPADDR5, value);
80004e68:	47b2                	lw	a5,12(sp)
80004e6a:	3b579073          	csrw	pmpaddr5,a5
        break;
80004e6e:	a891                	j	80004ec2 <.L37>

80004e70 <.L30>:
    case 6:
        write_csr(CSR_PMPADDR6, value);
80004e70:	47b2                	lw	a5,12(sp)
80004e72:	3b679073          	csrw	pmpaddr6,a5
        break;
80004e76:	a0b1                	j	80004ec2 <.L37>

80004e78 <.L29>:
    case 7:
        write_csr(CSR_PMPADDR7, value);
80004e78:	47b2                	lw	a5,12(sp)
80004e7a:	3b779073          	csrw	pmpaddr7,a5
        break;
80004e7e:	a091                	j	80004ec2 <.L37>

80004e80 <.L28>:
    case 8:
        write_csr(CSR_PMPADDR8, value);
80004e80:	47b2                	lw	a5,12(sp)
80004e82:	3b879073          	csrw	pmpaddr8,a5
        break;
80004e86:	a835                	j	80004ec2 <.L37>

80004e88 <.L27>:
    case 9:
        write_csr(CSR_PMPADDR9, value);
80004e88:	47b2                	lw	a5,12(sp)
80004e8a:	3b979073          	csrw	pmpaddr9,a5
        break;
80004e8e:	a815                	j	80004ec2 <.L37>

80004e90 <.L26>:
    case 10:
        write_csr(CSR_PMPADDR10, value);
80004e90:	47b2                	lw	a5,12(sp)
80004e92:	3ba79073          	csrw	pmpaddr10,a5
        break;
80004e96:	a035                	j	80004ec2 <.L37>

80004e98 <.L25>:
    case 11:
        write_csr(CSR_PMPADDR11, value);
80004e98:	47b2                	lw	a5,12(sp)
80004e9a:	3bb79073          	csrw	pmpaddr11,a5
        break;
80004e9e:	a015                	j	80004ec2 <.L37>

80004ea0 <.L24>:
    case 12:
        write_csr(CSR_PMPADDR12, value);
80004ea0:	47b2                	lw	a5,12(sp)
80004ea2:	3bc79073          	csrw	pmpaddr12,a5
        break;
80004ea6:	a831                	j	80004ec2 <.L37>

80004ea8 <.L23>:
    case 13:
        write_csr(CSR_PMPADDR13, value);
80004ea8:	47b2                	lw	a5,12(sp)
80004eaa:	3bd79073          	csrw	pmpaddr13,a5
        break;
80004eae:	a811                	j	80004ec2 <.L37>

80004eb0 <.L22>:
    case 14:
        write_csr(CSR_PMPADDR14, value);
80004eb0:	47b2                	lw	a5,12(sp)
80004eb2:	3be79073          	csrw	pmpaddr14,a5
        break;
80004eb6:	a031                	j	80004ec2 <.L37>

80004eb8 <.L20>:
    case 15:
        write_csr(CSR_PMPADDR15, value);
80004eb8:	47b2                	lw	a5,12(sp)
80004eba:	3bf79073          	csrw	pmpaddr15,a5
        break;
80004ebe:	a011                	j	80004ec2 <.L37>

80004ec0 <.L38>:
    default:
        /* Do nothing */
        break;
80004ec0:	0001                	nop

80004ec2 <.L37>:
    }
}
80004ec2:	0001                	nop
80004ec4:	0141                	addi	sp,sp,16
80004ec6:	8082                	ret

Disassembly of section .text.read_pma_cfg:

80004ec8 <read_pma_cfg>:
    return status_success;
}

#if (!defined(PMP_SUPPORT_PMA)) || (defined(PMP_SUPPORT_PMA) && (PMP_SUPPORT_PMA == 1))
uint32_t read_pma_cfg(uint32_t idx)
{
80004ec8:	7179                	addi	sp,sp,-48
80004eca:	c62a                	sw	a0,12(sp)
    uint32_t pma_cfg = 0;
80004ecc:	d602                	sw	zero,44(sp)
    switch (idx) {
80004ece:	4732                	lw	a4,12(sp)
80004ed0:	478d                	li	a5,3
80004ed2:	04f70763          	beq	a4,a5,80004f20 <.L73>
80004ed6:	4732                	lw	a4,12(sp)
80004ed8:	478d                	li	a5,3
80004eda:	04e7e963          	bltu	a5,a4,80004f2c <.L80>
80004ede:	4732                	lw	a4,12(sp)
80004ee0:	4789                	li	a5,2
80004ee2:	02f70963          	beq	a4,a5,80004f14 <.L75>
80004ee6:	4732                	lw	a4,12(sp)
80004ee8:	4789                	li	a5,2
80004eea:	04e7e163          	bltu	a5,a4,80004f2c <.L80>
80004eee:	47b2                	lw	a5,12(sp)
80004ef0:	c791                	beqz	a5,80004efc <.L76>
80004ef2:	4732                	lw	a4,12(sp)
80004ef4:	4785                	li	a5,1
80004ef6:	00f70963          	beq	a4,a5,80004f08 <.L77>
    case 3:
        pma_cfg = read_csr(CSR_PMACFG3);
        break;
    default:
        /* Do nothing */
        break;
80004efa:	a80d                	j	80004f2c <.L80>

80004efc <.L76>:
        pma_cfg = read_csr(CSR_PMACFG0);
80004efc:	bc0027f3          	csrr	a5,0xbc0
80004f00:	ce3e                	sw	a5,28(sp)
80004f02:	47f2                	lw	a5,28(sp)

80004f04 <.LBE24>:
80004f04:	d63e                	sw	a5,44(sp)
        break;
80004f06:	a025                	j	80004f2e <.L78>

80004f08 <.L77>:
        pma_cfg = read_csr(CSR_PMACFG1);
80004f08:	bc1027f3          	csrr	a5,0xbc1
80004f0c:	d03e                	sw	a5,32(sp)
80004f0e:	5782                	lw	a5,32(sp)

80004f10 <.LBE25>:
80004f10:	d63e                	sw	a5,44(sp)
        break;
80004f12:	a831                	j	80004f2e <.L78>

80004f14 <.L75>:
        pma_cfg = read_csr(CSR_PMACFG2);
80004f14:	bc2027f3          	csrr	a5,0xbc2
80004f18:	d23e                	sw	a5,36(sp)
80004f1a:	5792                	lw	a5,36(sp)

80004f1c <.LBE26>:
80004f1c:	d63e                	sw	a5,44(sp)
        break;
80004f1e:	a801                	j	80004f2e <.L78>

80004f20 <.L73>:
        pma_cfg = read_csr(CSR_PMACFG3);
80004f20:	bc3027f3          	csrr	a5,0xbc3
80004f24:	d43e                	sw	a5,40(sp)
80004f26:	57a2                	lw	a5,40(sp)

80004f28 <.LBE27>:
80004f28:	d63e                	sw	a5,44(sp)
        break;
80004f2a:	a011                	j	80004f2e <.L78>

80004f2c <.L80>:
        break;
80004f2c:	0001                	nop

80004f2e <.L78>:
    }
    return pma_cfg;
80004f2e:	57b2                	lw	a5,44(sp)
}
80004f30:	853e                	mv	a0,a5
80004f32:	6145                	addi	sp,sp,48
80004f34:	8082                	ret

Disassembly of section .text.write_pma_addr:

80004f36 <write_pma_addr>:
        /* Do nothing */
        break;
    }
}
void write_pma_addr(uint32_t value, uint32_t idx)
{
80004f36:	1141                	addi	sp,sp,-16
80004f38:	c62a                	sw	a0,12(sp)
80004f3a:	c42e                	sw	a1,8(sp)
    switch (idx) {
80004f3c:	4722                	lw	a4,8(sp)
80004f3e:	47bd                	li	a5,15
80004f40:	08e7ea63          	bltu	a5,a4,80004fd4 <.L109>
80004f44:	47a2                	lw	a5,8(sp)
80004f46:	00279713          	slli	a4,a5,0x2
80004f4a:	a1018793          	addi	a5,gp,-1520 # 800032a8 <.L92>
80004f4e:	97ba                	add	a5,a5,a4
80004f50:	439c                	lw	a5,0(a5)
80004f52:	8782                	jr	a5

80004f54 <.L107>:
    case 0:
        write_csr(CSR_PMAADDR0, value);
80004f54:	47b2                	lw	a5,12(sp)
80004f56:	bd079073          	csrw	0xbd0,a5
        break;
80004f5a:	a8b5                	j	80004fd6 <.L108>

80004f5c <.L106>:
    case 1:
        write_csr(CSR_PMAADDR1, value);
80004f5c:	47b2                	lw	a5,12(sp)
80004f5e:	bd179073          	csrw	0xbd1,a5
        break;
80004f62:	a895                	j	80004fd6 <.L108>

80004f64 <.L105>:
    case 2:
        write_csr(CSR_PMAADDR2, value);
80004f64:	47b2                	lw	a5,12(sp)
80004f66:	bd279073          	csrw	0xbd2,a5
        break;
80004f6a:	a0b5                	j	80004fd6 <.L108>

80004f6c <.L104>:
    case 3:
        write_csr(CSR_PMAADDR3, value);
80004f6c:	47b2                	lw	a5,12(sp)
80004f6e:	bd379073          	csrw	0xbd3,a5
        break;
80004f72:	a095                	j	80004fd6 <.L108>

80004f74 <.L103>:
    case 4:
        write_csr(CSR_PMAADDR4, value);
80004f74:	47b2                	lw	a5,12(sp)
80004f76:	bd479073          	csrw	0xbd4,a5
        break;
80004f7a:	a8b1                	j	80004fd6 <.L108>

80004f7c <.L102>:
    case 5:
        write_csr(CSR_PMAADDR5, value);
80004f7c:	47b2                	lw	a5,12(sp)
80004f7e:	bd579073          	csrw	0xbd5,a5
        break;
80004f82:	a891                	j	80004fd6 <.L108>

80004f84 <.L101>:
    case 6:
        write_csr(CSR_PMAADDR6, value);
80004f84:	47b2                	lw	a5,12(sp)
80004f86:	bd679073          	csrw	0xbd6,a5
        break;
80004f8a:	a0b1                	j	80004fd6 <.L108>

80004f8c <.L100>:
    case 7:
        write_csr(CSR_PMAADDR7, value);
80004f8c:	47b2                	lw	a5,12(sp)
80004f8e:	bd779073          	csrw	0xbd7,a5
        break;
80004f92:	a091                	j	80004fd6 <.L108>

80004f94 <.L99>:
    case 8:
        write_csr(CSR_PMAADDR8, value);
80004f94:	47b2                	lw	a5,12(sp)
80004f96:	bd879073          	csrw	0xbd8,a5
        break;
80004f9a:	a835                	j	80004fd6 <.L108>

80004f9c <.L98>:
    case 9:
        write_csr(CSR_PMAADDR9, value);
80004f9c:	47b2                	lw	a5,12(sp)
80004f9e:	bd979073          	csrw	0xbd9,a5
        break;
80004fa2:	a815                	j	80004fd6 <.L108>

80004fa4 <.L97>:
    case 10:
        write_csr(CSR_PMAADDR10, value);
80004fa4:	47b2                	lw	a5,12(sp)
80004fa6:	bda79073          	csrw	0xbda,a5
        break;
80004faa:	a035                	j	80004fd6 <.L108>

80004fac <.L96>:
    case 11:
        write_csr(CSR_PMAADDR11, value);
80004fac:	47b2                	lw	a5,12(sp)
80004fae:	bdb79073          	csrw	0xbdb,a5
        break;
80004fb2:	a015                	j	80004fd6 <.L108>

80004fb4 <.L95>:
    case 12:
        write_csr(CSR_PMAADDR12, value);
80004fb4:	47b2                	lw	a5,12(sp)
80004fb6:	bdc79073          	csrw	0xbdc,a5
        break;
80004fba:	a831                	j	80004fd6 <.L108>

80004fbc <.L94>:
    case 13:
        write_csr(CSR_PMAADDR13, value);
80004fbc:	47b2                	lw	a5,12(sp)
80004fbe:	bdd79073          	csrw	0xbdd,a5
        break;
80004fc2:	a811                	j	80004fd6 <.L108>

80004fc4 <.L93>:
    case 14:
        write_csr(CSR_PMAADDR14, value);
80004fc4:	47b2                	lw	a5,12(sp)
80004fc6:	bde79073          	csrw	0xbde,a5
        break;
80004fca:	a031                	j	80004fd6 <.L108>

80004fcc <.L91>:
    case 15:
        write_csr(CSR_PMAADDR15, value);
80004fcc:	47b2                	lw	a5,12(sp)
80004fce:	bdf79073          	csrw	0xbdf,a5
        break;
80004fd2:	a011                	j	80004fd6 <.L108>

80004fd4 <.L109>:
    default:
        /* Do nothing */
        break;
80004fd4:	0001                	nop

80004fd6 <.L108>:
    }
}
80004fd6:	0001                	nop
80004fd8:	0141                	addi	sp,sp,16
80004fda:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_unlock:

80004fdc <pwmv2_shadow_register_unlock>:
{
80004fdc:	1141                	addi	sp,sp,-16
80004fde:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL0 = PWM_UNLOCK_KEY;
80004fe0:	47b2                	lw	a5,12(sp)
80004fe2:	b0382737          	lui	a4,0xb0382
80004fe6:	60770713          	addi	a4,a4,1543 # b0382607 <__FLASH_segment_end__+0x2f382607>
80004fea:	c398                	sw	a4,0(a5)
}
80004fec:	0001                	nop
80004fee:	0141                	addi	sp,sp,16
80004ff0:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_trigmux:

80004ff2 <pwmv2_select_cmp_trigmux>:
{
80004ff2:	1141                	addi	sp,sp,-16
80004ff4:	c62a                	sw	a0,12(sp)
80004ff6:	87ae                	mv	a5,a1
80004ff8:	8732                	mv	a4,a2
80004ffa:	00f105a3          	sb	a5,11(sp)
80004ffe:	87ba                	mv	a5,a4
80005000:	00f10523          	sb	a5,10(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_TRIG_SEL_MASK) | PWMV2_CMP_CFG_CMP_TRIG_SEL_SET(trig_index);
80005004:	00b14783          	lbu	a5,11(sp)
80005008:	4732                	lw	a4,12(sp)
8000500a:	08078793          	addi	a5,a5,128 # 2000080 <_extram_size+0x80>
8000500e:	0792                	slli	a5,a5,0x4
80005010:	97ba                	add	a5,a5,a4
80005012:	4398                	lw	a4,0(a5)
80005014:	900007b7          	lui	a5,0x90000
80005018:	17fd                	addi	a5,a5,-1 # 8fffffff <__FLASH_segment_end__+0xeffffff>
8000501a:	00f776b3          	and	a3,a4,a5
8000501e:	00a14783          	lbu	a5,10(sp)
80005022:	01c79713          	slli	a4,a5,0x1c
80005026:	700007b7          	lui	a5,0x70000
8000502a:	8f7d                	and	a4,a4,a5
8000502c:	00b14783          	lbu	a5,11(sp)
80005030:	8f55                	or	a4,a4,a3
80005032:	46b2                	lw	a3,12(sp)
80005034:	08078793          	addi	a5,a5,128 # 70000080 <_extram_size+0x6e000080>
80005038:	0792                	slli	a5,a5,0x4
8000503a:	97b6                	add	a5,a5,a3
8000503c:	c398                	sw	a4,0(a5)
}
8000503e:	0001                	nop
80005040:	0141                	addi	sp,sp,16
80005042:	8082                	ret

Disassembly of section .text.pwmv2_cmp_update_trig_time:

80005044 <pwmv2_cmp_update_trig_time>:
{
80005044:	1141                	addi	sp,sp,-16
80005046:	c62a                	sw	a0,12(sp)
80005048:	87ae                	mv	a5,a1
8000504a:	8732                	mv	a4,a2
8000504c:	00f105a3          	sb	a5,11(sp)
80005050:	87ba                	mv	a5,a4
80005052:	00f10523          	sb	a5,10(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_UPDATE_TIME_MASK) | PWMV2_CMP_CFG_CMP_UPDATE_TIME_SET(trig_time);
80005056:	00b14783          	lbu	a5,11(sp)
8000505a:	4732                	lw	a4,12(sp)
8000505c:	08078793          	addi	a5,a5,128
80005060:	0792                	slli	a5,a5,0x4
80005062:	97ba                	add	a5,a5,a4
80005064:	4398                	lw	a4,0(a5)
80005066:	f90007b7          	lui	a5,0xf9000
8000506a:	17fd                	addi	a5,a5,-1 # f8ffffff <__AHB_SRAM_segment_end__+0x8df7fff>
8000506c:	00f776b3          	and	a3,a4,a5
80005070:	00a14783          	lbu	a5,10(sp)
80005074:	01879713          	slli	a4,a5,0x18
80005078:	070007b7          	lui	a5,0x7000
8000507c:	8f7d                	and	a4,a4,a5
8000507e:	00b14783          	lbu	a5,11(sp)
80005082:	8f55                	or	a4,a4,a3
80005084:	46b2                	lw	a3,12(sp)
80005086:	08078793          	addi	a5,a5,128 # 7000080 <_extram_size+0x5000080>
8000508a:	0792                	slli	a5,a5,0x4
8000508c:	97b6                	add	a5,a5,a3
8000508e:	c398                	sw	a4,0(a5)
}
80005090:	0001                	nop
80005092:	0141                	addi	sp,sp,16
80005094:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_source:

80005096 <pwmv2_select_cmp_source>:
{
80005096:	1141                	addi	sp,sp,-16
80005098:	c62a                	sw	a0,12(sp)
8000509a:	87ae                	mv	a5,a1
8000509c:	8736                	mv	a4,a3
8000509e:	00f105a3          	sb	a5,11(sp)
800050a2:	87b2                	mv	a5,a2
800050a4:	00f10523          	sb	a5,10(sp)
800050a8:	87ba                	mv	a5,a4
800050aa:	00f104a3          	sb	a5,9(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_IN_SEL_MASK) | PWMV2_CMP_CFG_CMP_IN_SEL_SET((cmp_sel + index));
800050ae:	00b14783          	lbu	a5,11(sp)
800050b2:	4732                	lw	a4,12(sp)
800050b4:	08078793          	addi	a5,a5,128
800050b8:	0792                	slli	a5,a5,0x4
800050ba:	97ba                	add	a5,a5,a4
800050bc:	4398                	lw	a4,0(a5)
800050be:	ffc107b7          	lui	a5,0xffc10
800050c2:	17fd                	addi	a5,a5,-1 # ffc0ffff <__AHB_SRAM_segment_end__+0xfa07fff>
800050c4:	00f776b3          	and	a3,a4,a5
800050c8:	00a14703          	lbu	a4,10(sp)
800050cc:	00914783          	lbu	a5,9(sp)
800050d0:	97ba                	add	a5,a5,a4
800050d2:	01079713          	slli	a4,a5,0x10
800050d6:	003f07b7          	lui	a5,0x3f0
800050da:	8f7d                	and	a4,a4,a5
800050dc:	00b14783          	lbu	a5,11(sp)
800050e0:	8f55                	or	a4,a4,a3
800050e2:	46b2                	lw	a3,12(sp)
800050e4:	08078793          	addi	a5,a5,128 # 3f0080 <__DLM_segment_end__+0x1b0080>
800050e8:	0792                	slli	a5,a5,0x4
800050ea:	97b6                	add	a5,a5,a3
800050ec:	c398                	sw	a4,0(a5)
}
800050ee:	0001                	nop
800050f0:	0141                	addi	sp,sp,16
800050f2:	8082                	ret

Disassembly of section .text.pwmv2_cmp_select_counter:

800050f4 <pwmv2_cmp_select_counter>:
{
800050f4:	1141                	addi	sp,sp,-16
800050f6:	c62a                	sw	a0,12(sp)
800050f8:	87ae                	mv	a5,a1
800050fa:	8732                	mv	a4,a2
800050fc:	00f105a3          	sb	a5,11(sp)
80005100:	87ba                	mv	a5,a4
80005102:	00f10523          	sb	a5,10(sp)
    if (cmp_index >= 16) {
80005106:	00b14703          	lbu	a4,11(sp)
8000510a:	47bd                	li	a5,15
8000510c:	02e7fc63          	bgeu	a5,a4,80005144 <.L10>
        pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_CNT_MASK) | PWMV2_CMP_CFG_CMP_CNT_SET((counter_index));
80005110:	00b14783          	lbu	a5,11(sp)
80005114:	4732                	lw	a4,12(sp)
80005116:	08078793          	addi	a5,a5,128
8000511a:	0792                	slli	a5,a5,0x4
8000511c:	97ba                	add	a5,a5,a4
8000511e:	4398                	lw	a4,0(a5)
80005120:	77d1                	lui	a5,0xffff4
80005122:	17fd                	addi	a5,a5,-1 # ffff3fff <__AHB_SRAM_segment_end__+0xfdebfff>
80005124:	00f776b3          	and	a3,a4,a5
80005128:	00a14783          	lbu	a5,10(sp)
8000512c:	07ba                	slli	a5,a5,0xe
8000512e:	0807c733          	zext.h	a4,a5
80005132:	00b14783          	lbu	a5,11(sp)
80005136:	8f55                	or	a4,a4,a3
80005138:	46b2                	lw	a3,12(sp)
8000513a:	08078793          	addi	a5,a5,128
8000513e:	0792                	slli	a5,a5,0x4
80005140:	97b6                	add	a5,a5,a3
80005142:	c398                	sw	a4,0(a5)

80005144 <.L10>:
}
80005144:	0001                	nop
80005146:	0141                	addi	sp,sp,16
80005148:	8082                	ret

Disassembly of section .text.pwmv2_config_async_fault_source:

8000514a <pwmv2_config_async_fault_source>:
        pwmv2_shadow_register_lock(pwm_x);
    }
}

void pwmv2_config_async_fault_source(PWMV2_Type *pwm_x, pwm_channel_t index, pwmv2_async_fault_source_config_t *config)
{
8000514a:	1141                	addi	sp,sp,-16
8000514c:	c62a                	sw	a0,12(sp)
8000514e:	87ae                	mv	a5,a1
80005150:	c232                	sw	a2,4(sp)
80005152:	00f105a3          	sb	a5,11(sp)
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
80005156:	00b14783          	lbu	a5,11(sp)
8000515a:	4732                	lw	a4,12(sp)
8000515c:	07c1                	addi	a5,a5,16
8000515e:	0792                	slli	a5,a5,0x4
80005160:	97ba                	add	a5,a5,a4
80005162:	4398                	lw	a4,0(a5)
80005164:	77fd                	lui	a5,0xfffff
80005166:	0bf78793          	addi	a5,a5,191 # fffff0bf <__AHB_SRAM_segment_end__+0xfdf70bf>
8000516a:	8f7d                	and	a4,a4,a5
        | PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_SET(config->async_signal_from_pad_index)
8000516c:	4792                	lw	a5,4(sp)
8000516e:	0007c783          	lbu	a5,0(a5)
80005172:	00879693          	slli	a3,a5,0x8
80005176:	6785                	lui	a5,0x1
80005178:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
8000517c:	8ff5                	and	a5,a5,a3
8000517e:	00f766b3          	or	a3,a4,a5
        | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_SET(config->fault_async_pad_level);
80005182:	4792                	lw	a5,4(sp)
80005184:	0017c783          	lbu	a5,1(a5)
80005188:	079a                	slli	a5,a5,0x6
8000518a:	0407f713          	andi	a4,a5,64
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
8000518e:	00b14783          	lbu	a5,11(sp)
        | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_SET(config->fault_async_pad_level);
80005192:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
80005194:	46b2                	lw	a3,12(sp)
80005196:	07c1                	addi	a5,a5,16
80005198:	0792                	slli	a5,a5,0x4
8000519a:	97b6                	add	a5,a5,a3
8000519c:	c398                	sw	a4,0(a5)
}
8000519e:	0001                	nop
800051a0:	0141                	addi	sp,sp,16
800051a2:	8082                	ret

Disassembly of section .text.pwmv2_config_pwm:

800051a4 <pwmv2_config_pwm>:

void pwmv2_config_pwm(PWMV2_Type *pwm_x, pwm_channel_t index,
                                  pwmv2_config_t *config, bool enable_pair_mode)
{
800051a4:	1101                	addi	sp,sp,-32
800051a6:	ce06                	sw	ra,28(sp)
800051a8:	c62a                	sw	a0,12(sp)
800051aa:	87ae                	mv	a5,a1
800051ac:	c232                	sw	a2,4(sp)
800051ae:	8736                	mv	a4,a3
800051b0:	00f105a3          	sb	a5,11(sp)
800051b4:	87ba                	mv	a5,a4
800051b6:	00f10523          	sb	a5,10(sp)
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
800051ba:	4792                	lw	a5,4(sp)
800051bc:	0047c783          	lbu	a5,4(a5)
800051c0:	01879713          	slli	a4,a5,0x18
800051c4:	010007b7          	lui	a5,0x1000
800051c8:	8f7d                	and	a4,a4,a5
                            PWMV2_PWM_CFG0_OUT_POLARITY_SET(config->invert_output) |
800051ca:	4792                	lw	a5,4(sp)
800051cc:	0037c783          	lbu	a5,3(a5) # 1000003 <_flash_size+0x3>
800051d0:	0786                	slli	a5,a5,0x1
800051d2:	8b89                	andi	a5,a5,2
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
800051d4:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_FAULT_EN_ASYNC_SET(config->enable_async_fault) |
800051d6:	4792                	lw	a5,4(sp)
800051d8:	0017c783          	lbu	a5,1(a5)
800051dc:	0796                	slli	a5,a5,0x5
800051de:	0207f793          	andi	a5,a5,32
                            PWMV2_PWM_CFG0_OUT_POLARITY_SET(config->invert_output) |
800051e2:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_FAULT_EN_SYNC_SET(config->enable_sync_fault) |
800051e4:	4792                	lw	a5,4(sp)
800051e6:	0027c783          	lbu	a5,2(a5)
800051ea:	0792                	slli	a5,a5,0x4
800051ec:	8bc1                	andi	a5,a5,16
                            PWMV2_PWM_CFG0_FAULT_EN_ASYNC_SET(config->enable_async_fault) |
800051ee:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_POL_UPDATE_SEL_SET(config->update_polarity_time) |
800051f0:	4792                	lw	a5,4(sp)
800051f2:	0087c783          	lbu	a5,8(a5)
800051f6:	078a                	slli	a5,a5,0x2
800051f8:	8b91                	andi	a5,a5,4
                            PWMV2_PWM_CFG0_FAULT_EN_SYNC_SET(config->enable_sync_fault) |
800051fa:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_POLARITY_OPT0_SET(config->enable_polarity_shadow);
800051fc:	4792                	lw	a5,4(sp)
800051fe:	0057c783          	lbu	a5,5(a5)
80005202:	86be                	mv	a3,a5
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
80005204:	00b14783          	lbu	a5,11(sp)
                            PWMV2_PWM_CFG0_POL_UPDATE_SEL_SET(config->update_polarity_time) |
80005208:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
8000520a:	46b2                	lw	a3,12(sp)
8000520c:	07c1                	addi	a5,a5,16
8000520e:	0792                	slli	a5,a5,0x4
80005210:	97b6                	add	a5,a5,a3
80005212:	c398                	sw	a4,0(a5)
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
80005214:	4792                	lw	a5,4(sp)
80005216:	0007c783          	lbu	a5,0(a5)
8000521a:	01c79713          	slli	a4,a5,0x1c
8000521e:	100007b7          	lui	a5,0x10000
80005222:	8f7d                	and	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_UPDATE_TIME_SET(config->force_shadow_trigger) |
80005224:	4792                	lw	a5,4(sp)
80005226:	00f7c783          	lbu	a5,15(a5) # 1000000f <_extram_size+0xe00000f>
8000522a:	01a79693          	slli	a3,a5,0x1a
8000522e:	0c0007b7          	lui	a5,0xc000
80005232:	8ff5                	and	a5,a5,a3
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
80005234:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FAULT_MODE_SET(config->fault_mode) |
80005236:	4792                	lw	a5,4(sp)
80005238:	00b7c783          	lbu	a5,11(a5) # c00000b <_extram_size+0xa00000b>
8000523c:	01879693          	slli	a3,a5,0x18
80005240:	030007b7          	lui	a5,0x3000
80005244:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FORCE_UPDATE_TIME_SET(config->force_shadow_trigger) |
80005246:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FAULT_REC_TIME_SET(config->fault_recovery_trigger) |
80005248:	4792                	lw	a5,4(sp)
8000524a:	00c7c783          	lbu	a5,12(a5) # 300000c <_extram_size+0x100000c>
8000524e:	01679693          	slli	a3,a5,0x16
80005252:	00c007b7          	lui	a5,0xc00
80005256:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FAULT_MODE_SET(config->fault_mode) |
80005258:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_PAIR_MODE_SET(enable_pair_mode) |
8000525a:	00a14783          	lbu	a5,10(sp)
8000525e:	01479693          	slli	a3,a5,0x14
80005262:	001007b7          	lui	a5,0x100
80005266:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FAULT_REC_TIME_SET(config->fault_recovery_trigger) |
80005268:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_PWM_LOGIC_SET(config->logic) |
8000526a:	4792                	lw	a5,4(sp)
8000526c:	0097c783          	lbu	a5,9(a5) # 100009 <__AXI_SRAM_segment_size__+0x80009>
80005270:	01279693          	slli	a3,a5,0x12
80005274:	000c07b7          	lui	a5,0xc0
80005278:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_PAIR_MODE_SET(enable_pair_mode) |
8000527a:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_TIME_SET(config->force_trigger) |
8000527c:	4792                	lw	a5,4(sp)
8000527e:	0117c783          	lbu	a5,17(a5) # c0011 <__AXI_SRAM_segment_size__+0x40011>
80005282:	01079693          	slli	a3,a5,0x10
80005286:	000307b7          	lui	a5,0x30
8000528a:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_PWM_LOGIC_SET(config->logic) |
8000528c:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_TRIG_SEL_SET(config->force_shadow_trigmux_index) |
8000528e:	4792                	lw	a5,4(sp)
80005290:	00e7c783          	lbu	a5,14(a5) # 3000e <__AHB_SRAM_segment_size__+0x2800e>
80005294:	00c79693          	slli	a3,a5,0xc
80005298:	679d                	lui	a5,0x7
8000529a:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FORCE_TIME_SET(config->force_trigger) |
8000529c:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_ACT_SEL_SET(config->force_trigmux_index) |
8000529e:	4792                	lw	a5,4(sp)
800052a0:	0107c783          	lbu	a5,16(a5) # 7010 <__HEAPSIZE__+0x3010>
800052a4:	07a2                	slli	a5,a5,0x8
800052a6:	7007f793          	andi	a5,a5,1792
                            PWMV2_PWM_CFG1_FORCE_TRIG_SEL_SET(config->force_shadow_trigmux_index) |
800052aa:	00f766b3          	or	a3,a4,a5
                            PWMV2_PWM_CFG1_FAULT_REC_SEL_SET(config->fault_recovery_trigmux_index);
800052ae:	4792                	lw	a5,4(sp)
800052b0:	00d7c783          	lbu	a5,13(a5)
800052b4:	0077f713          	andi	a4,a5,7
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
800052b8:	00b14783          	lbu	a5,11(sp)
                            PWMV2_PWM_CFG1_FORCE_ACT_SEL_SET(config->force_trigmux_index) |
800052bc:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
800052be:	46b2                	lw	a3,12(sp)
800052c0:	07c1                	addi	a5,a5,16
800052c2:	0792                	slli	a5,a5,0x4
800052c4:	97b6                	add	a5,a5,a3
800052c6:	c3d8                	sw	a4,4(a5)
    pwmv2_config_async_fault_source(pwm_x, index, &config->async_fault_source);
800052c8:	4792                	lw	a5,4(sp)
800052ca:	00678713          	addi	a4,a5,6
800052ce:	00b14783          	lbu	a5,11(sp)
800052d2:	863a                	mv	a2,a4
800052d4:	85be                	mv	a1,a5
800052d6:	4532                	lw	a0,12(sp)
800052d8:	3d8d                	jal	8000514a <pwmv2_config_async_fault_source>
    if (enable_pair_mode) {
800052da:	00a14783          	lbu	a5,10(sp)
800052de:	cf99                	beqz	a5,800052fc <.L28>
        pwmv2_set_dead_area_hrpwm(pwm_x, index, (uint16_t)config->dead_zone_in_half_cycle, config->dead_zone_hrpwm);
800052e0:	4792                	lw	a5,4(sp)
800052e2:	4bdc                	lw	a5,20(a5)
800052e4:	0807c733          	zext.h	a4,a5
800052e8:	4792                	lw	a5,4(sp)
800052ea:	0187c683          	lbu	a3,24(a5)
800052ee:	00b14783          	lbu	a5,11(sp)
800052f2:	863a                	mv	a2,a4
800052f4:	85be                	mv	a1,a5
800052f6:	4532                	lw	a0,12(sp)
800052f8:	715020ef          	jal	8000820c <pwmv2_set_dead_area_hrpwm>

800052fc <.L28>:
    }
}
800052fc:	0001                	nop
800052fe:	40f2                	lw	ra,28(sp)
80005300:	6105                	addi	sp,sp,32
80005302:	8082                	ret

Disassembly of section .text.adc16_get_default_config:

80005304 <adc16_get_default_config>:
#ifndef ADC16_RETRY_TO_GET_RESULT_COUNT
#define ADC16_RETRY_TO_GET_RESULT_COUNT (100U)
#endif

void adc16_get_default_config(adc16_config_t *config)
{
80005304:	1141                	addi	sp,sp,-16
80005306:	c62a                	sw	a0,12(sp)
    config->res                = adc16_res_16_bits;
80005308:	47b2                	lw	a5,12(sp)
8000530a:	4755                	li	a4,21
8000530c:	00e78023          	sb	a4,0(a5)
    config->conv_mode          = adc16_conv_mode_oneshot;
80005310:	47b2                	lw	a5,12(sp)
80005312:	000780a3          	sb	zero,1(a5)
    config->adc_clk_div        = adc16_clock_divider_1;
80005316:	47b2                	lw	a5,12(sp)
80005318:	4705                	li	a4,1
8000531a:	c3d8                	sw	a4,4(a5)
    config->wait_dis           = true;
8000531c:	47b2                	lw	a5,12(sp)
8000531e:	4705                	li	a4,1
80005320:	00e784a3          	sb	a4,9(a5)
    config->sel_sync_ahb       = true;
80005324:	47b2                	lw	a5,12(sp)
80005326:	4705                	li	a4,1
80005328:	00e78523          	sb	a4,10(a5)
    config->port3_realtime     = false;
8000532c:	47b2                	lw	a5,12(sp)
8000532e:	00078423          	sb	zero,8(a5)
    config->adc_ahb_en         = false;
80005332:	47b2                	lw	a5,12(sp)
80005334:	000785a3          	sb	zero,11(a5)
}
80005338:	0001                	nop
8000533a:	0141                	addi	sp,sp,16
8000533c:	8082                	ret

Disassembly of section .text.pcfg_dcdc_switch_to_dcm_mode:

8000533e <pcfg_dcdc_switch_to_dcm_mode>:
    ptr->DCDC_LPMODE = (ptr->DCDC_LPMODE & ~PCFG_DCDC_LPMODE_STBY_VOLT_MASK) | PCFG_DCDC_LPMODE_STBY_VOLT_SET(mv);
    return stat;
}

void pcfg_dcdc_switch_to_dcm_mode(PCFG_Type *ptr)
{
8000533e:	7139                	addi	sp,sp,-64
80005340:	c62a                	sw	a0,12(sp)
    const uint8_t pcfc_dcdc_min_duty_cycle[] = {
80005342:	a5018793          	addi	a5,gp,-1456 # 800032e8 <.LC0>
80005346:	0007a883          	lw	a7,0(a5)
8000534a:	0047a803          	lw	a6,4(a5)
8000534e:	4788                	lw	a0,8(a5)
80005350:	47cc                	lw	a1,12(a5)
80005352:	4b90                	lw	a2,16(a5)
80005354:	4bd4                	lw	a3,20(a5)
80005356:	4f98                	lw	a4,24(a5)
80005358:	4fdc                	lw	a5,28(a5)
8000535a:	ce46                	sw	a7,28(sp)
8000535c:	d042                	sw	a6,32(sp)
8000535e:	d22a                	sw	a0,36(sp)
80005360:	d42e                	sw	a1,40(sp)
80005362:	d632                	sw	a2,44(sp)
80005364:	d836                	sw	a3,48(sp)
80005366:	da3a                	sw	a4,52(sp)
80005368:	dc3e                	sw	a5,56(sp)
        0x76, 0x78, 0x78, 0x78, 0x78, 0x7A, 0x7A, 0x7A,
        0x7A, 0x7C, 0x7C, 0x7C, 0x7E, 0x7E, 0x7E, 0x7E
    };
    uint16_t voltage;

    ptr->DCDC_MODE |= 0x77000u;
8000536a:	47b2                	lw	a5,12(sp)
8000536c:	4b98                	lw	a4,16(a5)
8000536e:	000777b7          	lui	a5,0x77
80005372:	8f5d                	or	a4,a4,a5
80005374:	47b2                	lw	a5,12(sp)
80005376:	cb98                	sw	a4,16(a5)
    ptr->DCDC_ADVMODE = (ptr->DCDC_ADVMODE & ~0x73F0067u) | 0x4120067u;
80005378:	47b2                	lw	a5,12(sp)
8000537a:	5398                	lw	a4,32(a5)
8000537c:	f8c107b7          	lui	a5,0xf8c10
80005380:	f9878793          	addi	a5,a5,-104 # f8c0ff98 <__AHB_SRAM_segment_end__+0x8a07f98>
80005384:	8f7d                	and	a4,a4,a5
80005386:	041207b7          	lui	a5,0x4120
8000538a:	06778793          	addi	a5,a5,103 # 4120067 <_extram_size+0x2120067>
8000538e:	8f5d                	or	a4,a4,a5
80005390:	47b2                	lw	a5,12(sp)
80005392:	d398                	sw	a4,32(a5)
    ptr->DCDC_PROT &= ~PCFG_DCDC_PROT_SHORT_CURRENT_MASK;
80005394:	47b2                	lw	a5,12(sp)
80005396:	4f9c                	lw	a5,24(a5)
80005398:	fef7f713          	andi	a4,a5,-17
8000539c:	47b2                	lw	a5,12(sp)
8000539e:	cf98                	sw	a4,24(a5)
    ptr->DCDC_PROT |= PCFG_DCDC_PROT_DISABLE_SHORT_MASK;
800053a0:	47b2                	lw	a5,12(sp)
800053a2:	4f9c                	lw	a5,24(a5)
800053a4:	0807e713          	ori	a4,a5,128
800053a8:	47b2                	lw	a5,12(sp)
800053aa:	cf98                	sw	a4,24(a5)
    ptr->DCDC_MISC = 0x100000u;
800053ac:	47b2                	lw	a5,12(sp)
800053ae:	00100737          	lui	a4,0x100
800053b2:	d798                	sw	a4,40(a5)
    voltage = PCFG_DCDC_MODE_VOLT_GET(ptr->DCDC_MODE);
800053b4:	47b2                	lw	a5,12(sp)
800053b6:	4b9c                	lw	a5,16(a5)
800053b8:	0807c733          	zext.h	a4,a5
800053bc:	6785                	lui	a5,0x1
800053be:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
800053c0:	8ff9                	and	a5,a5,a4
800053c2:	02f11f23          	sh	a5,62(sp)
    voltage = (voltage - 600) / 25;
800053c6:	03e15783          	lhu	a5,62(sp)
800053ca:	da878793          	addi	a5,a5,-600
800053ce:	51eb8737          	lui	a4,0x51eb8
800053d2:	51f70713          	addi	a4,a4,1311 # 51eb851f <_extram_size+0x4feb851f>
800053d6:	02e79733          	mulh	a4,a5,a4
800053da:	870d                	srai	a4,a4,0x3
800053dc:	87fd                	srai	a5,a5,0x1f
800053de:	40f707b3          	sub	a5,a4,a5
800053e2:	02f11f23          	sh	a5,62(sp)
    ptr->DCDC_ADVPARAM = (ptr->DCDC_ADVPARAM & ~PCFG_DCDC_ADVPARAM_MIN_DUT_MASK) | PCFG_DCDC_ADVPARAM_MIN_DUT_SET(pcfc_dcdc_min_duty_cycle[voltage]);
800053e6:	47b2                	lw	a5,12(sp)
800053e8:	53d8                	lw	a4,36(a5)
800053ea:	77e1                	lui	a5,0xffff8
800053ec:	0ff78793          	addi	a5,a5,255 # ffff80ff <__AHB_SRAM_segment_end__+0xfdf00ff>
800053f0:	8f7d                	and	a4,a4,a5
800053f2:	03e15783          	lhu	a5,62(sp)
800053f6:	04078793          	addi	a5,a5,64
800053fa:	978a                	add	a5,a5,sp
800053fc:	fdc7c783          	lbu	a5,-36(a5)
80005400:	00879693          	slli	a3,a5,0x8
80005404:	67a1                	lui	a5,0x8
80005406:	f0078793          	addi	a5,a5,-256 # 7f00 <__FLASH_segment_used_size__+0x908>
8000540a:	8ff5                	and	a5,a5,a3
8000540c:	8f5d                	or	a4,a4,a5
8000540e:	47b2                	lw	a5,12(sp)
80005410:	d3d8                	sw	a4,36(a5)
}
80005412:	0001                	nop
80005414:	6121                	addi	sp,sp,64
80005416:	8082                	ret

Disassembly of section .text.qeiv2_config_phmax_phparam:

80005418 <qeiv2_config_phmax_phparam>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] phmax maximum phcnt number, phcnt will rollover to 0 when it upcount to (phmax-1)
 */
static inline void qeiv2_config_phmax_phparam(QEIV2_Type *qeiv2_x, uint32_t phmax)
{
80005418:	1101                	addi	sp,sp,-32
8000541a:	c62a                	sw	a0,12(sp)
8000541c:	c42e                	sw	a1,8(sp)
    uint32_t tmp;

    if (phmax > 0u) {
8000541e:	47a2                	lw	a5,8(sp)
80005420:	c781                	beqz	a5,80005428 <.L3>
        phmax--;
80005422:	47a2                	lw	a5,8(sp)
80005424:	17fd                	addi	a5,a5,-1
80005426:	c43e                	sw	a5,8(sp)

80005428 <.L3>:
    }
    qeiv2_x->PHCFG = QEIV2_PHCFG_PHMAX_SET(phmax);
80005428:	47b2                	lw	a5,12(sp)
8000542a:	4722                	lw	a4,8(sp)
8000542c:	c3d8                	sw	a4,4(a5)
    if (phmax == 0u) {
8000542e:	47a2                	lw	a5,8(sp)
80005430:	e791                	bnez	a5,8000543c <.L4>
        qeiv2_x->PHASE_PARAM = 0xFFFFFFFFu;
80005432:	47b2                	lw	a5,12(sp)
80005434:	577d                	li	a4,-1
80005436:	22e7a823          	sw	a4,560(a5)
    } else {
        tmp = (0x80000000u / (phmax + 1u));
        tmp <<= 1u;
        qeiv2_x->PHASE_PARAM = QEIV2_PHASE_PARAM_PHASE_PARAM_SET(tmp);
    }
}
8000543a:	a839                	j	80005458 <.L6>

8000543c <.L4>:
        tmp = (0x80000000u / (phmax + 1u));
8000543c:	47a2                	lw	a5,8(sp)
8000543e:	0785                	addi	a5,a5,1
80005440:	80000737          	lui	a4,0x80000
80005444:	02f757b3          	divu	a5,a4,a5
80005448:	ce3e                	sw	a5,28(sp)
        tmp <<= 1u;
8000544a:	47f2                	lw	a5,28(sp)
8000544c:	0786                	slli	a5,a5,0x1
8000544e:	ce3e                	sw	a5,28(sp)
        qeiv2_x->PHASE_PARAM = QEIV2_PHASE_PARAM_PHASE_PARAM_SET(tmp);
80005450:	47b2                	lw	a5,12(sp)
80005452:	4772                	lw	a4,28(sp)
80005454:	22e7a823          	sw	a4,560(a5)

80005458 <.L6>:
}
80005458:	0001                	nop
8000545a:	6105                	addi	sp,sp,32
8000545c:	8082                	ret

Disassembly of section .text.qeiv2_reset_counter:

8000545e <qeiv2_reset_counter>:
 * @brief reset zcnt, spdcnt and tmrcnt to 0, reset phcnt to phidx.
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 */
static inline void qeiv2_reset_counter(QEIV2_Type *qeiv2_x)
{
8000545e:	1141                	addi	sp,sp,-16
80005460:	c62a                	sw	a0,12(sp)
    qeiv2_x->CR |= QEIV2_CR_RSTCNT_MASK;
80005462:	47b2                	lw	a5,12(sp)
80005464:	439c                	lw	a5,0(a5)
80005466:	0107e713          	ori	a4,a5,16
8000546a:	47b2                	lw	a5,12(sp)
8000546c:	c398                	sw	a4,0(a5)
}
8000546e:	0001                	nop
80005470:	0141                	addi	sp,sp,16
80005472:	8082                	ret

Disassembly of section .text.qeiv2_release_counter:

80005474 <qeiv2_release_counter>:
 * @brief release counter.
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 */
static inline void qeiv2_release_counter(QEIV2_Type *qeiv2_x)
{
80005474:	1141                	addi	sp,sp,-16
80005476:	c62a                	sw	a0,12(sp)
    qeiv2_x->CR &= ~QEIV2_CR_RSTCNT_MASK;
80005478:	47b2                	lw	a5,12(sp)
8000547a:	439c                	lw	a5,0(a5)
8000547c:	fef7f713          	andi	a4,a5,-17
80005480:	47b2                	lw	a5,12(sp)
80005482:	c398                	sw	a4,0(a5)
}
80005484:	0001                	nop
80005486:	0141                	addi	sp,sp,16
80005488:	8082                	ret

Disassembly of section .text.qeiv2_select_spd_tmr_register_content:

8000548a <qeiv2_select_spd_tmr_register_content>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] content @ref qeiv2_spd_tmr_content_t
 */
static inline void qeiv2_select_spd_tmr_register_content(QEIV2_Type *qeiv2_x, qeiv2_spd_tmr_content_t content)
{
8000548a:	1141                	addi	sp,sp,-16
8000548c:	c62a                	sw	a0,12(sp)
8000548e:	87ae                	mv	a5,a1
80005490:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_RD_SEL_MASK) | QEIV2_CR_RD_SEL_SET(content);
80005494:	47b2                	lw	a5,12(sp)
80005496:	439c                	lw	a5,0(a5)
80005498:	ff77f713          	andi	a4,a5,-9
8000549c:	00b14783          	lbu	a5,11(sp)
800054a0:	078e                	slli	a5,a5,0x3
800054a2:	8ba1                	andi	a5,a5,8
800054a4:	8f5d                	or	a4,a4,a5
800054a6:	47b2                	lw	a5,12(sp)
800054a8:	c398                	sw	a4,0(a5)
}
800054aa:	0001                	nop
800054ac:	0141                	addi	sp,sp,16
800054ae:	8082                	ret

Disassembly of section .text.qeiv2_config_mode:

800054b0 <qeiv2_config_mode>:
#include "hpm_qeiv2_drv.h"
#include "hpm_enc_pos_drv.h"
#include <assert.h>

void qeiv2_config_mode(QEIV2_Type *qeiv2_x, qeiv2_mode_config_t *config)
{
800054b0:	1101                	addi	sp,sp,-32
800054b2:	ce06                	sw	ra,28(sp)
800054b4:	c62a                	sw	a0,12(sp)
800054b6:	c42e                	sw	a1,8(sp)
    qeiv2_reset_counter(qeiv2_x);
800054b8:	4532                	lw	a0,12(sp)
800054ba:	3755                	jal	8000545e <qeiv2_reset_counter>
    qeiv2_set_work_mode(qeiv2_x, config->work_mode);
800054bc:	47a2                	lw	a5,8(sp)
800054be:	0007c783          	lbu	a5,0(a5)
800054c2:	85be                	mv	a1,a5
800054c4:	4532                	lw	a0,12(sp)
800054c6:	16f030ef          	jal	80008e34 <qeiv2_set_work_mode>
    qeiv2_select_spd_tmr_register_content(qeiv2_x, config->spd_tmr_content_sel);
800054ca:	47a2                	lw	a5,8(sp)
800054cc:	0017c783          	lbu	a5,1(a5)
800054d0:	85be                	mv	a1,a5
800054d2:	4532                	lw	a0,12(sp)
800054d4:	3f5d                	jal	8000548a <qeiv2_select_spd_tmr_register_content>
    qeiv2_config_z_phase_counter_mode(qeiv2_x, config->z_count_inc_mode);
800054d6:	47a2                	lw	a5,8(sp)
800054d8:	0027c783          	lbu	a5,2(a5)
800054dc:	85be                	mv	a1,a5
800054de:	4532                	lw	a0,12(sp)
800054e0:	0bd030ef          	jal	80008d9c <qeiv2_config_z_phase_counter_mode>
    qeiv2_config_phmax_phparam(qeiv2_x, config->phcnt_max);
800054e4:	47a2                	lw	a5,8(sp)
800054e6:	43dc                	lw	a5,4(a5)
800054e8:	85be                	mv	a1,a5
800054ea:	4532                	lw	a0,12(sp)
800054ec:	3735                	jal	80005418 <qeiv2_config_phmax_phparam>
    qeiv2_config_z_phase_calibration(qeiv2_x, config->phcnt_idx, config->z_cali_enable, config->z_cali_ignore_ab);
800054ee:	47a2                	lw	a5,8(sp)
800054f0:	47d8                	lw	a4,12(a5)
800054f2:	47a2                	lw	a5,8(sp)
800054f4:	0087c603          	lbu	a2,8(a5)
800054f8:	47a2                	lw	a5,8(sp)
800054fa:	0097c783          	lbu	a5,9(a5)
800054fe:	86be                	mv	a3,a5
80005500:	85ba                	mv	a1,a4
80005502:	4532                	lw	a0,12(sp)
80005504:	0c9030ef          	jal	80008dcc <qeiv2_config_z_phase_calibration>
    if (config->work_mode == qeiv2_work_mode_abz) {
80005508:	47a2                	lw	a5,8(sp)
8000550a:	0007c783          	lbu	a5,0(a5)
8000550e:	eb91                	bnez	a5,80005522 <.L33>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, false, true, true);
80005510:	4785                	li	a5,1
80005512:	4705                	li	a4,1
80005514:	4681                	li	a3,0
80005516:	4605                	li	a2,1
80005518:	4585                	li	a1,1
8000551a:	4532                	lw	a0,12(sp)
8000551c:	13d030ef          	jal	80008e58 <qeiv2_config_abz_uvw_signal_edge>
80005520:	a8a9                	j	8000557a <.L34>

80005522 <.L33>:
    } else if (config->work_mode == qeiv2_work_mode_pd) {
80005522:	47a2                	lw	a5,8(sp)
80005524:	0007c703          	lbu	a4,0(a5)
80005528:	4785                	li	a5,1
8000552a:	00f71b63          	bne	a4,a5,80005540 <.L35>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, false, false, true, true);
8000552e:	4785                	li	a5,1
80005530:	4705                	li	a4,1
80005532:	4681                	li	a3,0
80005534:	4601                	li	a2,0
80005536:	4585                	li	a1,1
80005538:	4532                	lw	a0,12(sp)
8000553a:	11f030ef          	jal	80008e58 <qeiv2_config_abz_uvw_signal_edge>
8000553e:	a835                	j	8000557a <.L34>

80005540 <.L35>:
    } else if (config->work_mode == qeiv2_work_mode_ud) {
80005540:	47a2                	lw	a5,8(sp)
80005542:	0007c703          	lbu	a4,0(a5)
80005546:	4789                	li	a5,2
80005548:	00f71b63          	bne	a4,a5,8000555e <.L36>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, false, true, true);
8000554c:	4785                	li	a5,1
8000554e:	4705                	li	a4,1
80005550:	4681                	li	a3,0
80005552:	4605                	li	a2,1
80005554:	4585                	li	a1,1
80005556:	4532                	lw	a0,12(sp)
80005558:	101030ef          	jal	80008e58 <qeiv2_config_abz_uvw_signal_edge>
8000555c:	a839                	j	8000557a <.L34>

8000555e <.L36>:
    } else if (config->work_mode == qeiv2_work_mode_uvw) {
8000555e:	47a2                	lw	a5,8(sp)
80005560:	0007c703          	lbu	a4,0(a5)
80005564:	478d                	li	a5,3
80005566:	00f71a63          	bne	a4,a5,8000557a <.L34>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, true, true, true);
8000556a:	4785                	li	a5,1
8000556c:	4705                	li	a4,1
8000556e:	4685                	li	a3,1
80005570:	4605                	li	a2,1
80005572:	4585                	li	a1,1
80005574:	4532                	lw	a0,12(sp)
80005576:	0e3030ef          	jal	80008e58 <qeiv2_config_abz_uvw_signal_edge>

8000557a <.L34>:
    } else {
        ;
    }
    qeiv2_release_counter(qeiv2_x);
8000557a:	4532                	lw	a0,12(sp)
8000557c:	3de5                	jal	80005474 <qeiv2_release_counter>
}
8000557e:	0001                	nop
80005580:	40f2                	lw	ra,28(sp)
80005582:	6105                	addi	sp,sp,32
80005584:	8082                	ret

Disassembly of section .text.qeiv2_config_filter:

80005586 <qeiv2_config_filter>:

    return status_success;
}

void qeiv2_config_filter(QEIV2_Type *qeiv2_x, qeiv2_filter_phase_t phase, bool outinv, qeiv2_filter_mode_t mode, bool sync, uint32_t filtlen)
{
80005586:	1101                	addi	sp,sp,-32
80005588:	c62a                	sw	a0,12(sp)
8000558a:	c23e                	sw	a5,4(sp)
8000558c:	87ae                	mv	a5,a1
8000558e:	00f105a3          	sb	a5,11(sp)
80005592:	87b2                	mv	a5,a2
80005594:	00f10523          	sb	a5,10(sp)
80005598:	87b6                	mv	a5,a3
8000559a:	00f104a3          	sb	a5,9(sp)
8000559e:	87ba                	mv	a5,a4
800055a0:	00f10423          	sb	a5,8(sp)
    uint32_t len = filtlen;
800055a4:	4792                	lw	a5,4(sp)
800055a6:	ce3e                	sw	a5,28(sp)
    uint8_t shift;
    for (shift = 0; shift <= 7u; shift++) {
800055a8:	00010da3          	sb	zero,27(sp)
800055ac:	a00d                	j	800055ce <.L81>

800055ae <.L85>:
        if (shift > 0) {
800055ae:	01b14783          	lbu	a5,27(sp)
800055b2:	c781                	beqz	a5,800055ba <.L82>
            len >>= 1u;
800055b4:	47f2                	lw	a5,28(sp)
800055b6:	8385                	srli	a5,a5,0x1
800055b8:	ce3e                	sw	a5,28(sp)

800055ba <.L82>:
        }
        if (len <= 0x1FFu) {
800055ba:	4772                	lw	a4,28(sp)
800055bc:	1ff00793          	li	a5,511
800055c0:	00e7fd63          	bgeu	a5,a4,800055da <.L87>
    for (shift = 0; shift <= 7u; shift++) {
800055c4:	01b14783          	lbu	a5,27(sp)
800055c8:	0785                	addi	a5,a5,1
800055ca:	00f10da3          	sb	a5,27(sp)

800055ce <.L81>:
800055ce:	01b14703          	lbu	a4,27(sp)
800055d2:	479d                	li	a5,7
800055d4:	fce7fde3          	bgeu	a5,a4,800055ae <.L85>
800055d8:	a011                	j	800055dc <.L84>

800055da <.L87>:
            break;
800055da:	0001                	nop

800055dc <.L84>:
        }
    }
    if (len > 0x1FFu) {
800055dc:	4772                	lw	a4,28(sp)
800055de:	1ff00793          	li	a5,511
800055e2:	00e7f863          	bgeu	a5,a4,800055f2 <.L86>
        len = 0x1FFu;
800055e6:	1ff00793          	li	a5,511
800055ea:	ce3e                	sw	a5,28(sp)
        shift = 7u;
800055ec:	479d                	li	a5,7
800055ee:	00f10da3          	sb	a5,27(sp)

800055f2 <.L86>:
    }

    qeiv2_x->FILT_CFG[phase] =
        QEIV2_FILT_CFG_OUTINV_SET(outinv) | QEIV2_FILT_CFG_MODE_SET(mode) | QEIV2_FILT_CFG_SYNCEN_SET(sync) | QEIV2_FILT_CFG_FILTLEN_SET(((shift << 9u) | len));
800055f2:	00a14783          	lbu	a5,10(sp)
800055f6:	01079713          	slli	a4,a5,0x10
800055fa:	67c1                	lui	a5,0x10
800055fc:	8f7d                	and	a4,a4,a5
800055fe:	00914783          	lbu	a5,9(sp)
80005602:	07b6                	slli	a5,a5,0xd
80005604:	0807c7b3          	zext.h	a5,a5
80005608:	8f5d                	or	a4,a4,a5
8000560a:	00814783          	lbu	a5,8(sp)
8000560e:	00c79693          	slli	a3,a5,0xc
80005612:	6785                	lui	a5,0x1
80005614:	8ff5                	and	a5,a5,a3
80005616:	00f766b3          	or	a3,a4,a5
8000561a:	01b14783          	lbu	a5,27(sp)
8000561e:	00979713          	slli	a4,a5,0x9
80005622:	47f2                	lw	a5,28(sp)
80005624:	8f5d                	or	a4,a4,a5
80005626:	6785                	lui	a5,0x1
80005628:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
8000562a:	8f7d                	and	a4,a4,a5
    qeiv2_x->FILT_CFG[phase] =
8000562c:	00b14783          	lbu	a5,11(sp)
        QEIV2_FILT_CFG_OUTINV_SET(outinv) | QEIV2_FILT_CFG_MODE_SET(mode) | QEIV2_FILT_CFG_SYNCEN_SET(sync) | QEIV2_FILT_CFG_FILTLEN_SET(((shift << 9u) | len));
80005630:	8f55                	or	a4,a4,a3
    qeiv2_x->FILT_CFG[phase] =
80005632:	46b2                	lw	a3,12(sp)
80005634:	02478793          	addi	a5,a5,36
80005638:	078a                	slli	a5,a5,0x2
8000563a:	97b6                	add	a5,a5,a3
8000563c:	c398                	sw	a4,0(a5)
}
8000563e:	0001                	nop
80005640:	6105                	addi	sp,sp,32
80005642:	8082                	ret

Disassembly of section .text.hpm_mcl_abz_get_theta:

80005644 <hpm_mcl_abz_get_theta>:
#ifdef HPMSOC_HAS_HPMSDK_QEIV2
#include "hpm_qeiv2_drv.h"
#endif

hpm_mcl_stat_t hpm_mcl_abz_get_theta(void *qei_base, uint32_t phase_count, float deta_theta, float *theta)
{
80005644:	7179                	addi	sp,sp,-48
80005646:	d606                	sw	ra,44(sp)
80005648:	c62a                	sw	a0,12(sp)
8000564a:	c42e                	sw	a1,8(sp)
8000564c:	e22a                	fsw	fa0,4(sp)
8000564e:	c032                	sw	a2,0(sp)
    uint32_t  pos;
    float angle = 0.0;
80005650:	ce02                	sw	zero,28(sp)

    MCL_ASSERT_OPT(theta != NULL, mcl_invalid_pointer);
80005652:	4782                	lw	a5,0(sp)
80005654:	eb91                	bnez	a5,80005668 <.L6>
80005656:	46d1                	li	a3,20
80005658:	a7018613          	addi	a2,gp,-1424 # 80003308 <.LC0>
8000565c:	458d                	li	a1,3
8000565e:	abc18513          	addi	a0,gp,-1348 # 80003354 <.LC1>
80005662:	2f3d                	jal	80005da0 <printf>
80005664:	478d                	li	a5,3
80005666:	a02d                	j	80005690 <.L7>

80005668 <.L6>:
#ifdef HPMSOC_HAS_HPMSDK_QEI
    pos = qei_get_current_phase_phcnt((QEI_Type *)qei_base);
#endif
#ifdef HPMSOC_HAS_HPMSDK_QEIV2
    pos = qeiv2_get_current_phase_phcnt((QEIV2_Type *)qei_base);
80005668:	4532                	lw	a0,12(sp)
8000566a:	1a3030ef          	jal	8000900c <qeiv2_get_current_phase_phcnt>
8000566e:	cc2a                	sw	a0,24(sp)
#endif
    angle = pos % phase_count;
80005670:	4762                	lw	a4,24(sp)
80005672:	47a2                	lw	a5,8(sp)
80005674:	02f777b3          	remu	a5,a4,a5
80005678:	d017f7d3          	fcvt.s.wu	fa5,a5
8000567c:	ee3e                	fsw	fa5,28(sp)
    angle *= deta_theta;
8000567e:	6772                	flw	fa4,28(sp)
80005680:	6792                	flw	fa5,4(sp)
80005682:	10f777d3          	fmul.s	fa5,fa4,fa5
80005686:	ee3e                	fsw	fa5,28(sp)
    *theta = angle;
80005688:	4782                	lw	a5,0(sp)
8000568a:	67f2                	flw	fa5,28(sp)
8000568c:	e39c                	fsw	fa5,0(a5)

    return mcl_success;
8000568e:	4781                	li	a5,0

80005690 <.L7>:
}
80005690:	853e                	mv	a0,a5
80005692:	50b2                	lw	ra,44(sp)
80005694:	6145                	addi	sp,sp,48
80005696:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_xtoa:

80005698 <__SEGGER_RTL_xtoa>:
80005698:	882e                	mv	a6,a1
8000569a:	ca91                	beqz	a3,800056ae <__SEGGER_RTL_xtoa+0x16>
8000569c:	00180693          	addi	a3,a6,1
800056a0:	02d00593          	li	a1,45
800056a4:	00b80023          	sb	a1,0(a6)
800056a8:	40a00533          	neg	a0,a0
800056ac:	a011                	j	800056b0 <__SEGGER_RTL_xtoa+0x18>
800056ae:	86c2                	mv	a3,a6
800056b0:	ffe68713          	addi	a4,a3,-2 # f3fffffe <__AHB_SRAM_segment_end__+0x3df7ffe>
800056b4:	48a5                	li	a7,9
800056b6:	85aa                	mv	a1,a0
800056b8:	02c55533          	divu	a0,a0,a2
800056bc:	02c507b3          	mul	a5,a0,a2
800056c0:	40f587b3          	sub	a5,a1,a5
800056c4:	00f8e563          	bltu	a7,a5,800056ce <__SEGGER_RTL_xtoa+0x36>
800056c8:	03078793          	addi	a5,a5,48
800056cc:	a019                	j	800056d2 <__SEGGER_RTL_xtoa+0x3a>
800056ce:	05778793          	addi	a5,a5,87
800056d2:	00f70123          	sb	a5,2(a4) # 80000002 <_extram_size+0x7e000002>
800056d6:	0705                	addi	a4,a4,1
800056d8:	fcc5ffe3          	bgeu	a1,a2,800056b6 <__SEGGER_RTL_xtoa+0x1e>
800056dc:	00070123          	sb	zero,2(a4)
800056e0:	0006c503          	lbu	a0,0(a3)
800056e4:	85ba                	mv	a1,a4
800056e6:	00174603          	lbu	a2,1(a4)
800056ea:	00a700a3          	sb	a0,1(a4)
800056ee:	00168513          	addi	a0,a3,1
800056f2:	00c68023          	sb	a2,0(a3)
800056f6:	177d                	addi	a4,a4,-1
800056f8:	86aa                	mv	a3,a0
800056fa:	feb563e3          	bltu	a0,a1,800056e0 <__SEGGER_RTL_xtoa+0x48>
800056fe:	8542                	mv	a0,a6
80005700:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_X_assert:

80005702 <__SEGGER_RTL_X_assert>:
80005702:	1101                	addi	sp,sp,-32
80005704:	ce06                	sw	ra,28(sp)
80005706:	cc22                	sw	s0,24(sp)
80005708:	ca26                	sw	s1,20(sp)
8000570a:	86b2                	mv	a3,a2
8000570c:	842e                	mv	s0,a1
8000570e:	84aa                	mv	s1,a0
80005710:	004c                	addi	a1,sp,4
80005712:	4629                	li	a2,10
80005714:	8536                	mv	a0,a3
80005716:	169030ef          	jal	8000907e <itoa>
8000571a:	8522                	mv	a0,s0
8000571c:	1f1030ef          	jal	8000910c <__SEGGER_RTL_puts_no_nl>
80005720:	8000a537          	lui	a0,0x8000a
80005724:	e0550513          	addi	a0,a0,-507 # 80009e05 <.L.str>
80005728:	1e5030ef          	jal	8000910c <__SEGGER_RTL_puts_no_nl>
8000572c:	0048                	addi	a0,sp,4
8000572e:	1df030ef          	jal	8000910c <__SEGGER_RTL_puts_no_nl>
80005732:	0e718513          	addi	a0,gp,231 # 8000397f <.L.str.1>
80005736:	1d7030ef          	jal	8000910c <__SEGGER_RTL_puts_no_nl>
8000573a:	8526                	mv	a0,s1
8000573c:	1d1030ef          	jal	8000910c <__SEGGER_RTL_puts_no_nl>
80005740:	8000a537          	lui	a0,0x8000a
80005744:	e0750513          	addi	a0,a0,-505 # 80009e07 <.L.str.2>
80005748:	1c5030ef          	jal	8000910c <__SEGGER_RTL_puts_no_nl>
8000574c:	15f030ef          	jal	800090aa <abort>

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_DFL:

80005750 <__SEGGER_RTL_SIGNAL_SIG_DFL>:
80005750:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_ERR:

80005752 <__SEGGER_RTL_SIGNAL_SIG_ERR>:
80005752:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_IGN:

80005754 <__SEGGER_RTL_SIGNAL_SIG_IGN>:
80005754:	8082                	ret

Disassembly of section .text.libc.__floatundisf:

80005756 <__floatundisf>:
80005756:	e581                	bnez	a1,8000575e <.L__floatundisf_big>
80005758:	d0157553          	fcvt.s.wu	fa0,a0
8000575c:	8082                	ret

8000575e <.L__floatundisf_big>:
8000575e:	c9ad                	beqz	a1,800057d0 <.L__floatundisf_high_word_zero>
80005760:	4701                	li	a4,0
80005762:	0105d693          	srli	a3,a1,0x10
80005766:	e299                	bnez	a3,8000576c <.Ltmp30>
80005768:	0741                	addi	a4,a4,16
8000576a:	05c2                	slli	a1,a1,0x10

8000576c <.Ltmp30>:
8000576c:	0185d693          	srli	a3,a1,0x18
80005770:	e299                	bnez	a3,80005776 <.Ltmp31>
80005772:	0721                	addi	a4,a4,8
80005774:	05a2                	slli	a1,a1,0x8

80005776 <.Ltmp31>:
80005776:	01c5d693          	srli	a3,a1,0x1c
8000577a:	e299                	bnez	a3,80005780 <.Ltmp32>
8000577c:	0711                	addi	a4,a4,4
8000577e:	0592                	slli	a1,a1,0x4

80005780 <.Ltmp32>:
80005780:	01e5d693          	srli	a3,a1,0x1e
80005784:	e299                	bnez	a3,8000578a <.Ltmp33>
80005786:	0709                	addi	a4,a4,2
80005788:	058a                	slli	a1,a1,0x2

8000578a <.Ltmp33>:
8000578a:	0005c463          	bltz	a1,80005792 <.Ltmp34>
8000578e:	0705                	addi	a4,a4,1
80005790:	0586                	slli	a1,a1,0x1

80005792 <.Ltmp34>:
80005792:	fff74613          	not	a2,a4
80005796:	00c556b3          	srl	a3,a0,a2
8000579a:	8285                	srli	a3,a3,0x1
8000579c:	8dd5                	or	a1,a1,a3
8000579e:	00e51533          	sll	a0,a0,a4
800057a2:	0be60613          	addi	a2,a2,190
800057a6:	00a03533          	snez	a0,a0
800057aa:	8dc9                	or	a1,a1,a0

800057ac <.L__floatundisf_round_and_pack>:
800057ac:	065e                	slli	a2,a2,0x17
800057ae:	0085d513          	srli	a0,a1,0x8
800057b2:	05de                	slli	a1,a1,0x17
800057b4:	0005a333          	sltz	t1,a1
800057b8:	95ae                	add	a1,a1,a1
800057ba:	959a                	add	a1,a1,t1
800057bc:	0005d663          	bgez	a1,800057c8 <.L__floatundisf_round_down>
800057c0:	95ae                	add	a1,a1,a1
800057c2:	00b035b3          	snez	a1,a1
800057c6:	952e                	add	a0,a0,a1

800057c8 <.L__floatundisf_round_down>:
800057c8:	9532                	add	a0,a0,a2

800057ca <.L__floatundisf_done>:
800057ca:	f0050553          	fmv.w.x	fa0,a0
800057ce:	8082                	ret

800057d0 <.L__floatundisf_high_word_zero>:
800057d0:	dd6d                	beqz	a0,800057ca <.L__floatundisf_done>
800057d2:	09d00613          	li	a2,157
800057d6:	01055693          	srli	a3,a0,0x10
800057da:	e299                	bnez	a3,800057e0 <.Ltmp35>
800057dc:	0542                	slli	a0,a0,0x10
800057de:	1641                	addi	a2,a2,-16

800057e0 <.Ltmp35>:
800057e0:	01855693          	srli	a3,a0,0x18
800057e4:	e299                	bnez	a3,800057ea <.Ltmp36>
800057e6:	0522                	slli	a0,a0,0x8
800057e8:	1661                	addi	a2,a2,-8

800057ea <.Ltmp36>:
800057ea:	01c55693          	srli	a3,a0,0x1c
800057ee:	e299                	bnez	a3,800057f4 <.Ltmp37>
800057f0:	0512                	slli	a0,a0,0x4
800057f2:	1671                	addi	a2,a2,-4

800057f4 <.Ltmp37>:
800057f4:	01e55693          	srli	a3,a0,0x1e
800057f8:	e299                	bnez	a3,800057fe <.Ltmp38>
800057fa:	050a                	slli	a0,a0,0x2
800057fc:	1679                	addi	a2,a2,-2

800057fe <.Ltmp38>:
800057fe:	00054463          	bltz	a0,80005806 <.Ltmp39>
80005802:	0506                	slli	a0,a0,0x1
80005804:	167d                	addi	a2,a2,-1

80005806 <.Ltmp39>:
80005806:	85aa                	mv	a1,a0
80005808:	4501                	li	a0,0
8000580a:	b74d                	j	800057ac <.L__floatundisf_round_and_pack>

Disassembly of section .text.libc.__extendsfdf2:

8000580c <__extendsfdf2>:
8000580c:	e0050553          	fmv.x.w	a0,fa0
80005810:	00151293          	slli	t0,a0,0x1
80005814:	010006b7          	lui	a3,0x1000
80005818:	02d2ea63          	bltu	t0,a3,8000584c <.L__extendsfdf2_subnormal>
8000581c:	0042d593          	srli	a1,t0,0x4
80005820:	38000637          	lui	a2,0x38000
80005824:	95b2                	add	a1,a1,a2
80005826:	01f55693          	srli	a3,a0,0x1f
8000582a:	06fe                	slli	a3,a3,0x1f
8000582c:	8dd5                	or	a1,a1,a3
8000582e:	0576                	slli	a0,a0,0x1d
80005830:	ff0006b7          	lui	a3,0xff000
80005834:	00d2f363          	bgeu	t0,a3,8000583a <.L__extendsfdf2_inf_nan>
80005838:	8082                	ret

8000583a <.L__extendsfdf2_inf_nan>:
8000583a:	38000637          	lui	a2,0x38000
8000583e:	95b2                	add	a1,a1,a2
80005840:	00d28563          	beq	t0,a3,8000584a <.L__extendsfdf2_ret>
80005844:	00080637          	lui	a2,0x80
80005848:	8dd1                	or	a1,a1,a2

8000584a <.L__extendsfdf2_ret>:
8000584a:	8082                	ret

8000584c <.L__extendsfdf2_subnormal>:
8000584c:	01f55593          	srli	a1,a0,0x1f
80005850:	05fe                	slli	a1,a1,0x1f
80005852:	4501                	li	a0,0
80005854:	8082                	ret

Disassembly of section .text.libc.__truncdfsf2:

80005856 <__truncdfsf2>:
80005856:	00159693          	slli	a3,a1,0x1
8000585a:	82d5                	srli	a3,a3,0x15
8000585c:	7ff00613          	li	a2,2047
80005860:	04c68a63          	beq	a3,a2,800058b4 <.L__truncdfsf2_inf_nan>
80005864:	c8068693          	addi	a3,a3,-896 # fefffc80 <__AHB_SRAM_segment_end__+0xedf7c80>
80005868:	04d05063          	blez	a3,800058a8 <.L__truncdfsf2_underflow>
8000586c:	0ff00613          	li	a2,255
80005870:	04c6f663          	bgeu	a3,a2,800058bc <.L__truncdfsf2_inf>
80005874:	06de                	slli	a3,a3,0x17
80005876:	01f5d613          	srli	a2,a1,0x1f
8000587a:	067e                	slli	a2,a2,0x1f
8000587c:	8ed1                	or	a3,a3,a2
8000587e:	05b2                	slli	a1,a1,0xc
80005880:	01455613          	srli	a2,a0,0x14
80005884:	8dd1                	or	a1,a1,a2
80005886:	81a5                	srli	a1,a1,0x9
80005888:	00251613          	slli	a2,a0,0x2
8000588c:	00062733          	sltz	a4,a2
80005890:	9632                	add	a2,a2,a2
80005892:	000627b3          	sltz	a5,a2
80005896:	9632                	add	a2,a2,a2
80005898:	963a                	add	a2,a2,a4
8000589a:	c211                	beqz	a2,8000589e <.L__truncdfsf2_no_round_tie>
8000589c:	95be                	add	a1,a1,a5

8000589e <.L__truncdfsf2_no_round_tie>:
8000589e:	00d58533          	add	a0,a1,a3
800058a2:	f0050553          	fmv.w.x	fa0,a0
800058a6:	8082                	ret

800058a8 <.L__truncdfsf2_underflow>:
800058a8:	01f5d513          	srli	a0,a1,0x1f
800058ac:	057e                	slli	a0,a0,0x1f
800058ae:	f0050553          	fmv.w.x	fa0,a0
800058b2:	8082                	ret

800058b4 <.L__truncdfsf2_inf_nan>:
800058b4:	00c59693          	slli	a3,a1,0xc
800058b8:	8ec9                	or	a3,a3,a0
800058ba:	ea91                	bnez	a3,800058ce <.L__truncdfsf2_nan>

800058bc <.L__truncdfsf2_inf>:
800058bc:	81fd                	srli	a1,a1,0x1f
800058be:	05fe                	slli	a1,a1,0x1f
800058c0:	7f800537          	lui	a0,0x7f800
800058c4:	8d4d                	or	a0,a0,a1
800058c6:	4581                	li	a1,0
800058c8:	f0050553          	fmv.w.x	fa0,a0
800058cc:	8082                	ret

800058ce <.L__truncdfsf2_nan>:
800058ce:	800006b7          	lui	a3,0x80000
800058d2:	00d5f633          	and	a2,a1,a3
800058d6:	058e                	slli	a1,a1,0x3
800058d8:	8175                	srli	a0,a0,0x1d
800058da:	8d4d                	or	a0,a0,a1
800058dc:	0506                	slli	a0,a0,0x1
800058de:	8105                	srli	a0,a0,0x1
800058e0:	8d51                	or	a0,a0,a2
800058e2:	82a5                	srli	a3,a3,0x9
800058e4:	8d55                	or	a0,a0,a3
800058e6:	f0050553          	fmv.w.x	fa0,a0
800058ea:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isnan:

800058ec <__SEGGER_RTL_float32_isnan>:
800058ec:	e0051553          	fclass.s	a0,fa0
800058f0:	30057513          	andi	a0,a0,768
800058f4:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isinf:

800058f6 <__SEGGER_RTL_float32_isinf>:
800058f6:	e0051553          	fclass.s	a0,fa0
800058fa:	08157513          	andi	a0,a0,129
800058fe:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isnormal:

80005900 <__SEGGER_RTL_float32_isnormal>:
80005900:	e0051553          	fclass.s	a0,fa0
80005904:	04257513          	andi	a0,a0,66
80005908:	8082                	ret

Disassembly of section .text.libc.frexpf:

8000590a <frexpf>:
8000590a:	e00505d3          	fmv.x.w	a1,fa0
8000590e:	0175d613          	srli	a2,a1,0x17
80005912:	0ff67613          	zext.b	a2,a2
80005916:	0ff00693          	li	a3,255
8000591a:	00d60363          	beq	a2,a3,80005920 <frexpf+0x16>
8000591e:	e601                	bnez	a2,80005926 <frexpf+0x1c>
80005920:	00052023          	sw	zero,0(a0) # 7f800000 <_extram_size+0x7d800000>
80005924:	8082                	ret
80005926:	f8260613          	addi	a2,a2,-126 # 7ff82 <__DLM_segment_size__+0x3ff82>
8000592a:	c110                	sw	a2,0(a0)
8000592c:	80800537          	lui	a0,0x80800
80005930:	157d                	addi	a0,a0,-1 # 807fffff <__FLASH_segment_used_end__+0x7f5a07>
80005932:	8d6d                	and	a0,a0,a1
80005934:	3f0005b7          	lui	a1,0x3f000
80005938:	8d4d                	or	a0,a0,a1
8000593a:	f0050553          	fmv.w.x	fa0,a0
8000593e:	8082                	ret

Disassembly of section .text.libc.fmodf:

80005940 <fmodf>:
80005940:	e0051553          	fclass.s	a0,fa0
80005944:	3bf57593          	andi	a1,a0,959
80005948:	e1e5                	bnez	a1,80005a28 <fmodf+0xe8>
8000594a:	e00595d3          	fclass.s	a1,fa1
8000594e:	3bf5f593          	andi	a1,a1,959
80005952:	e9f9                	bnez	a1,80005a28 <fmodf+0xe8>
80005954:	e0058653          	fmv.x.w	a2,fa1
80005958:	e0050753          	fmv.x.w	a4,fa0
8000595c:	80000537          	lui	a0,0x80000
80005960:	00171593          	slli	a1,a4,0x1
80005964:	0015d693          	srli	a3,a1,0x1
80005968:	00a77833          	and	a6,a4,a0
8000596c:	0cd67963          	bgeu	a2,a3,80005a3e <fmodf+0xfe>
80005970:	008007b7          	lui	a5,0x800
80005974:	81e1                	srli	a1,a1,0x18
80005976:	fff78513          	addi	a0,a5,-1 # 7fffff <__DLM_segment_end__+0x5bffff>
8000597a:	c589                	beqz	a1,80005984 <fmodf+0x44>
8000597c:	00a776b3          	and	a3,a4,a0
80005980:	8edd                	or	a3,a3,a5
80005982:	a831                	j	8000599e <fmodf+0x5e>
80005984:	0176d593          	srli	a1,a3,0x17
80005988:	e991                	bnez	a1,8000599c <fmodf+0x5c>
8000598a:	8736                	mv	a4,a3
8000598c:	00171693          	slli	a3,a4,0x1
80005990:	01675793          	srli	a5,a4,0x16
80005994:	15fd                	addi	a1,a1,-1 # 3effffff <_extram_size+0x3cffffff>
80005996:	8736                	mv	a4,a3
80005998:	dbf5                	beqz	a5,8000598c <fmodf+0x4c>
8000599a:	a011                	j	8000599e <fmodf+0x5e>
8000599c:	4581                	li	a1,0
8000599e:	00161713          	slli	a4,a2,0x1
800059a2:	8361                	srli	a4,a4,0x18
800059a4:	c711                	beqz	a4,800059b0 <fmodf+0x70>
800059a6:	8d71                	and	a0,a0,a2
800059a8:	00800637          	lui	a2,0x800
800059ac:	8e49                	or	a2,a2,a0
800059ae:	a829                	j	800059c8 <fmodf+0x88>
800059b0:	4701                	li	a4,0
800059b2:	01765513          	srli	a0,a2,0x17
800059b6:	e909                	bnez	a0,800059c8 <fmodf+0x88>
800059b8:	87b2                	mv	a5,a2
800059ba:	00179613          	slli	a2,a5,0x1
800059be:	0167d513          	srli	a0,a5,0x16
800059c2:	177d                	addi	a4,a4,-1
800059c4:	87b2                	mv	a5,a2
800059c6:	d975                	beqz	a0,800059ba <fmodf+0x7a>
800059c8:	02b75063          	bge	a4,a1,800059e8 <fmodf+0xa8>
800059cc:	40c687b3          	sub	a5,a3,a2
800059d0:	0007c563          	bltz	a5,800059da <fmodf+0x9a>
800059d4:	02c68063          	beq	a3,a2,800059f4 <fmodf+0xb4>
800059d8:	a011                	j	800059dc <fmodf+0x9c>
800059da:	87b6                	mv	a5,a3
800059dc:	15fd                	addi	a1,a1,-1
800059de:	00179693          	slli	a3,a5,0x1
800059e2:	feb745e3          	blt	a4,a1,800059cc <fmodf+0x8c>
800059e6:	85ba                	mv	a1,a4
800059e8:	40c68733          	sub	a4,a3,a2
800059ec:	00074763          	bltz	a4,800059fa <fmodf+0xba>
800059f0:	00c69663          	bne	a3,a2,800059fc <fmodf+0xbc>
800059f4:	f0080553          	fmv.w.x	fa0,a6
800059f8:	8082                	ret
800059fa:	8736                	mv	a4,a3
800059fc:	01775513          	srli	a0,a4,0x17
80005a00:	e909                	bnez	a0,80005a12 <fmodf+0xd2>
80005a02:	00171613          	slli	a2,a4,0x1
80005a06:	01675513          	srli	a0,a4,0x16
80005a0a:	15fd                	addi	a1,a1,-1
80005a0c:	8732                	mv	a4,a2
80005a0e:	d975                	beqz	a0,80005a02 <fmodf+0xc2>
80005a10:	a011                	j	80005a14 <fmodf+0xd4>
80005a12:	863a                	mv	a2,a4
80005a14:	02b05863          	blez	a1,80005a44 <fmodf+0x104>
80005a18:	fff58693          	addi	a3,a1,-1
80005a1c:	06de                	slli	a3,a3,0x17
80005a1e:	96c2                	add	a3,a3,a6
80005a20:	9636                	add	a2,a2,a3
80005a22:	f0060553          	fmv.w.x	fa0,a2
80005a26:	8082                	ret
80005a28:	30057593          	andi	a1,a0,768
80005a2c:	fded                	bnez	a1,80005a26 <fmodf+0xe6>
80005a2e:	e00595d3          	fclass.s	a1,fa1
80005a32:	3005f613          	andi	a2,a1,768
80005a36:	ce09                	beqz	a2,80005a50 <fmodf+0x110>
80005a38:	20b58553          	fmv.s	fa0,fa1
80005a3c:	8082                	ret
80005a3e:	fad60be3          	beq	a2,a3,800059f4 <fmodf+0xb4>
80005a42:	b7d5                	j	80005a26 <fmodf+0xe6>
80005a44:	4681                	li	a3,0
80005a46:	4505                	li	a0,1
80005a48:	8d0d                	sub	a0,a0,a1
80005a4a:	00a65633          	srl	a2,a2,a0
80005a4e:	b7f9                	j	80005a1c <fmodf+0xdc>
80005a50:	f00007d3          	fmv.w.x	fa5,zero
80005a54:	a0f52653          	feq.s	a2,fa0,fa5
80005a58:	c601                	beqz	a2,80005a60 <fmodf+0x120>
80005a5a:	a0f5a653          	feq.s	a2,fa1,fa5
80005a5e:	d661                	beqz	a2,80005a26 <fmodf+0xe6>
80005a60:	08157513          	andi	a0,a0,129
80005a64:	c511                	beqz	a0,80005a70 <fmodf+0x130>
80005a66:	7fc00537          	lui	a0,0x7fc00
80005a6a:	f0050553          	fmv.w.x	fa0,a0
80005a6e:	8082                	ret
80005a70:	0815f513          	andi	a0,a1,129
80005a74:	f94d                	bnez	a0,80005a26 <fmodf+0xe6>
80005a76:	e0058553          	fmv.x.w	a0,fa1
80005a7a:	0506                	slli	a0,a0,0x1
80005a7c:	00155613          	srli	a2,a0,0x1
80005a80:	ec061ce3          	bnez	a2,80005958 <fmodf+0x18>
80005a84:	b7cd                	j	80005a66 <fmodf+0x126>

Disassembly of section .text.libc.abs:

80005a86 <abs>:
80005a86:	41f55593          	srai	a1,a0,0x1f
80005a8a:	8d2d                	xor	a0,a0,a1
80005a8c:	8d0d                	sub	a0,a0,a1
80005a8e:	8082                	ret

Disassembly of section .text.libc.memcpy:

80005a90 <memcpy>:
80005a90:	c251                	beqz	a2,80005b14 <.Lmemcpy_done>
80005a92:	87aa                	mv	a5,a0
80005a94:	00b546b3          	xor	a3,a0,a1
80005a98:	06fa                	slli	a3,a3,0x1e
80005a9a:	e2bd                	bnez	a3,80005b00 <.Lmemcpy_byte_copy>
80005a9c:	01e51693          	slli	a3,a0,0x1e
80005aa0:	ce81                	beqz	a3,80005ab8 <.Lmemcpy_aligned>

80005aa2 <.Lmemcpy_word_align>:
80005aa2:	00058683          	lb	a3,0(a1)
80005aa6:	00d50023          	sb	a3,0(a0) # 7fc00000 <_extram_size+0x7dc00000>
80005aaa:	0585                	addi	a1,a1,1
80005aac:	0505                	addi	a0,a0,1
80005aae:	167d                	addi	a2,a2,-1 # 7fffff <__DLM_segment_end__+0x5bffff>
80005ab0:	c22d                	beqz	a2,80005b12 <.Lmemcpy_memcpy_end>
80005ab2:	01e51693          	slli	a3,a0,0x1e
80005ab6:	f6f5                	bnez	a3,80005aa2 <.Lmemcpy_word_align>

80005ab8 <.Lmemcpy_aligned>:
80005ab8:	02000693          	li	a3,32
80005abc:	02d66763          	bltu	a2,a3,80005aea <.Lmemcpy_word_copy>

80005ac0 <.Lmemcpy_aligned_block_copy_loop>:
80005ac0:	4198                	lw	a4,0(a1)
80005ac2:	c118                	sw	a4,0(a0)
80005ac4:	41d8                	lw	a4,4(a1)
80005ac6:	c158                	sw	a4,4(a0)
80005ac8:	4598                	lw	a4,8(a1)
80005aca:	c518                	sw	a4,8(a0)
80005acc:	45d8                	lw	a4,12(a1)
80005ace:	c558                	sw	a4,12(a0)
80005ad0:	4998                	lw	a4,16(a1)
80005ad2:	c918                	sw	a4,16(a0)
80005ad4:	49d8                	lw	a4,20(a1)
80005ad6:	c958                	sw	a4,20(a0)
80005ad8:	4d98                	lw	a4,24(a1)
80005ada:	cd18                	sw	a4,24(a0)
80005adc:	4dd8                	lw	a4,28(a1)
80005ade:	cd58                	sw	a4,28(a0)
80005ae0:	9536                	add	a0,a0,a3
80005ae2:	95b6                	add	a1,a1,a3
80005ae4:	8e15                	sub	a2,a2,a3
80005ae6:	fcd67de3          	bgeu	a2,a3,80005ac0 <.Lmemcpy_aligned_block_copy_loop>

80005aea <.Lmemcpy_word_copy>:
80005aea:	c605                	beqz	a2,80005b12 <.Lmemcpy_memcpy_end>
80005aec:	4691                	li	a3,4
80005aee:	00d66963          	bltu	a2,a3,80005b00 <.Lmemcpy_byte_copy>

80005af2 <.Lmemcpy_word_copy_loop>:
80005af2:	4198                	lw	a4,0(a1)
80005af4:	c118                	sw	a4,0(a0)
80005af6:	9536                	add	a0,a0,a3
80005af8:	95b6                	add	a1,a1,a3
80005afa:	8e15                	sub	a2,a2,a3
80005afc:	fed67be3          	bgeu	a2,a3,80005af2 <.Lmemcpy_word_copy_loop>

80005b00 <.Lmemcpy_byte_copy>:
80005b00:	ca09                	beqz	a2,80005b12 <.Lmemcpy_memcpy_end>

80005b02 <.Lmemcpy_byte_copy_loop>:
80005b02:	00058703          	lb	a4,0(a1)
80005b06:	00e50023          	sb	a4,0(a0)
80005b0a:	0585                	addi	a1,a1,1
80005b0c:	0505                	addi	a0,a0,1
80005b0e:	167d                	addi	a2,a2,-1
80005b10:	fa6d                	bnez	a2,80005b02 <.Lmemcpy_byte_copy_loop>

80005b12 <.Lmemcpy_memcpy_end>:
80005b12:	853e                	mv	a0,a5

80005b14 <.Lmemcpy_done>:
80005b14:	8082                	ret

Disassembly of section .text.libc.strnlen:

80005b16 <strnlen>:
80005b16:	cda9                	beqz	a1,80005b70 <strnlen+0x5a>
80005b18:	00054603          	lbu	a2,0(a0)
80005b1c:	ca31                	beqz	a2,80005b70 <strnlen+0x5a>
80005b1e:	ffc57713          	andi	a4,a0,-4
80005b22:	00357613          	andi	a2,a0,3
80005b26:	00351693          	slli	a3,a0,0x3
80005b2a:	95b2                	add	a1,a1,a2
80005b2c:	4310                	lw	a2,0(a4)
80005b2e:	57fd                	li	a5,-1
80005b30:	00d796b3          	sll	a3,a5,a3
80005b34:	fff6c693          	not	a3,a3
80005b38:	4791                	li	a5,4
80005b3a:	8ed1                	or	a3,a3,a2
80005b3c:	02f5ed63          	bltu	a1,a5,80005b76 <strnlen+0x60>
80005b40:	01010637          	lui	a2,0x1010
80005b44:	808087b7          	lui	a5,0x80808
80005b48:	10060893          	addi	a7,a2,256 # 1010100 <_flash_size+0x10100>
80005b4c:	08078793          	addi	a5,a5,128 # 80808080 <__FLASH_segment_used_end__+0x7fda88>
80005b50:	480d                	li	a6,3
80005b52:	863a                	mv	a2,a4
80005b54:	40d88733          	sub	a4,a7,a3
80005b58:	8f55                	or	a4,a4,a3
80005b5a:	8f7d                	and	a4,a4,a5
80005b5c:	00f71c63          	bne	a4,a5,80005b74 <strnlen+0x5e>
80005b60:	4254                	lw	a3,4(a2)
80005b62:	00460713          	addi	a4,a2,4
80005b66:	15f1                	addi	a1,a1,-4
80005b68:	863a                	mv	a2,a4
80005b6a:	feb865e3          	bltu	a6,a1,80005b54 <strnlen+0x3e>
80005b6e:	a021                	j	80005b76 <strnlen+0x60>
80005b70:	4501                	li	a0,0
80005b72:	8082                	ret
80005b74:	8732                	mv	a4,a2
80005b76:	0ff6f613          	zext.b	a2,a3
80005b7a:	c215                	beqz	a2,80005b9e <strnlen+0x88>
80005b7c:	6641                	lui	a2,0x10
80005b7e:	f0060613          	addi	a2,a2,-256 # ff00 <__AHB_SRAM_segment_size__+0x7f00>
80005b82:	8e75                	and	a2,a2,a3
80005b84:	ce01                	beqz	a2,80005b9c <strnlen+0x86>
80005b86:	00ff0637          	lui	a2,0xff0
80005b8a:	8e75                	and	a2,a2,a3
80005b8c:	c205                	beqz	a2,80005bac <strnlen+0x96>
80005b8e:	82e1                	srli	a3,a3,0x18
80005b90:	00d03633          	snez	a2,a3
80005b94:	060d                	addi	a2,a2,3 # ff0003 <__DLM_segment_end__+0xdb0003>
80005b96:	00b67663          	bgeu	a2,a1,80005ba2 <strnlen+0x8c>
80005b9a:	a029                	j	80005ba4 <strnlen+0x8e>
80005b9c:	4605                	li	a2,1
80005b9e:	00b66363          	bltu	a2,a1,80005ba4 <strnlen+0x8e>
80005ba2:	862e                	mv	a2,a1
80005ba4:	40a70533          	sub	a0,a4,a0
80005ba8:	9532                	add	a0,a0,a2
80005baa:	8082                	ret
80005bac:	4609                	li	a2,2
80005bae:	feb67ae3          	bgeu	a2,a1,80005ba2 <strnlen+0x8c>
80005bb2:	bfcd                	j	80005ba4 <strnlen+0x8e>

Disassembly of section .text.libc.__SEGGER_RTL_pow10f:

80005bb4 <__SEGGER_RTL_pow10f>:
80005bb4:	3f8006b7          	lui	a3,0x3f800
80005bb8:	f00687d3          	fmv.w.x	fa5,a3
80005bbc:	20f78553          	fmv.s	fa0,fa5
80005bc0:	c505                	beqz	a0,80005be8 <__SEGGER_RTL_pow10f+0x34>
80005bc2:	41f55593          	srai	a1,a0,0x1f
80005bc6:	00b54633          	xor	a2,a0,a1
80005bca:	40b605b3          	sub	a1,a2,a1
80005bce:	adc18613          	addi	a2,gp,-1316 # 80003374 <__SEGGER_RTL_aPower2f>
80005bd2:	f0068553          	fmv.w.x	fa0,a3
80005bd6:	0015f693          	andi	a3,a1,1
80005bda:	c681                	beqz	a3,80005be2 <__SEGGER_RTL_pow10f+0x2e>
80005bdc:	6218                	flw	fa4,0(a2)
80005bde:	10e57553          	fmul.s	fa0,fa0,fa4
80005be2:	8185                	srli	a1,a1,0x1
80005be4:	0611                	addi	a2,a2,4
80005be6:	f9e5                	bnez	a1,80005bd6 <__SEGGER_RTL_pow10f+0x22>
80005be8:	00055463          	bgez	a0,80005bf0 <__SEGGER_RTL_pow10f+0x3c>
80005bec:	18a7f553          	fdiv.s	fa0,fa5,fa0
80005bf0:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_putc:

80005bf2 <__SEGGER_RTL_putc>:
80005bf2:	1141                	addi	sp,sp,-16
80005bf4:	c606                	sw	ra,12(sp)
80005bf6:	c422                	sw	s0,8(sp)
80005bf8:	842a                	mv	s0,a0
80005bfa:	4908                	lw	a0,16(a0)
80005bfc:	00b103a3          	sb	a1,7(sp)
80005c00:	c11d                	beqz	a0,80005c26 <__SEGGER_RTL_putc+0x34>
80005c02:	4010                	lw	a2,0(s0)
80005c04:	4054                	lw	a3,4(s0)
80005c06:	06d67f63          	bgeu	a2,a3,80005c84 <__SEGGER_RTL_putc+0x92>
80005c0a:	4850                	lw	a2,20(s0)
80005c0c:	00160693          	addi	a3,a2,1
80005c10:	9532                	add	a0,a0,a2
80005c12:	c854                	sw	a3,20(s0)
80005c14:	00b50023          	sb	a1,0(a0)
80005c18:	4848                	lw	a0,20(s0)
80005c1a:	4c0c                	lw	a1,24(s0)
80005c1c:	06b51463          	bne	a0,a1,80005c84 <__SEGGER_RTL_putc+0x92>
80005c20:	8522                	mv	a0,s0
80005c22:	2885                	jal	80005c92 <__SEGGER_RTL_prin_flush>
80005c24:	a085                	j	80005c84 <__SEGGER_RTL_putc+0x92>
80005c26:	4448                	lw	a0,12(s0)
80005c28:	c105                	beqz	a0,80005c48 <__SEGGER_RTL_putc+0x56>
80005c2a:	4010                	lw	a2,0(s0)
80005c2c:	4054                	lw	a3,4(s0)
80005c2e:	04d67b63          	bgeu	a2,a3,80005c84 <__SEGGER_RTL_putc+0x92>
80005c32:	00160713          	addi	a4,a2,1
80005c36:	8eb9                	xor	a3,a3,a4
80005c38:	0016b693          	seqz	a3,a3
80005c3c:	16fd                	addi	a3,a3,-1 # 3f7fffff <_extram_size+0x3d7fffff>
80005c3e:	8df5                	and	a1,a1,a3
80005c40:	9532                	add	a0,a0,a2
80005c42:	00b50023          	sb	a1,0(a0)
80005c46:	a83d                	j	80005c84 <__SEGGER_RTL_putc+0x92>
80005c48:	4408                	lw	a0,8(s0)
80005c4a:	c115                	beqz	a0,80005c6e <__SEGGER_RTL_putc+0x7c>
80005c4c:	4010                	lw	a2,0(s0)
80005c4e:	4054                	lw	a3,4(s0)
80005c50:	02d67a63          	bgeu	a2,a3,80005c84 <__SEGGER_RTL_putc+0x92>
80005c54:	00160713          	addi	a4,a2,1
80005c58:	060a                	slli	a2,a2,0x2
80005c5a:	8eb9                	xor	a3,a3,a4
80005c5c:	0016b693          	seqz	a3,a3
80005c60:	16fd                	addi	a3,a3,-1
80005c62:	8df5                	and	a1,a1,a3
80005c64:	0ff5f593          	zext.b	a1,a1
80005c68:	9532                	add	a0,a0,a2
80005c6a:	c10c                	sw	a1,0(a0)
80005c6c:	a821                	j	80005c84 <__SEGGER_RTL_putc+0x92>
80005c6e:	5014                	lw	a3,32(s0)
80005c70:	ca91                	beqz	a3,80005c84 <__SEGGER_RTL_putc+0x92>
80005c72:	4008                	lw	a0,0(s0)
80005c74:	404c                	lw	a1,4(s0)
80005c76:	00b57763          	bgeu	a0,a1,80005c84 <__SEGGER_RTL_putc+0x92>
80005c7a:	00710593          	addi	a1,sp,7
80005c7e:	4605                	li	a2,1
80005c80:	8522                	mv	a0,s0
80005c82:	9682                	jalr	a3
80005c84:	4008                	lw	a0,0(s0)
80005c86:	0505                	addi	a0,a0,1
80005c88:	c008                	sw	a0,0(s0)
80005c8a:	40b2                	lw	ra,12(sp)
80005c8c:	4422                	lw	s0,8(sp)
80005c8e:	0141                	addi	sp,sp,16
80005c90:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_prin_flush:

80005c92 <__SEGGER_RTL_prin_flush>:
80005c92:	4950                	lw	a2,20(a0)
80005c94:	ce19                	beqz	a2,80005cb2 <__SEGGER_RTL_prin_flush+0x20>
80005c96:	1141                	addi	sp,sp,-16
80005c98:	c606                	sw	ra,12(sp)
80005c9a:	c422                	sw	s0,8(sp)
80005c9c:	842a                	mv	s0,a0
80005c9e:	5114                	lw	a3,32(a0)
80005ca0:	c681                	beqz	a3,80005ca8 <__SEGGER_RTL_prin_flush+0x16>
80005ca2:	480c                	lw	a1,16(s0)
80005ca4:	8522                	mv	a0,s0
80005ca6:	9682                	jalr	a3
80005ca8:	00042a23          	sw	zero,20(s0)
80005cac:	40b2                	lw	ra,12(sp)
80005cae:	4422                	lw	s0,8(sp)
80005cb0:	0141                	addi	sp,sp,16
80005cb2:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_print_padding:

80005cb4 <__SEGGER_RTL_print_padding>:
80005cb4:	02c05963          	blez	a2,80005ce6 <__SEGGER_RTL_print_padding+0x32>
80005cb8:	1101                	addi	sp,sp,-32
80005cba:	ce06                	sw	ra,28(sp)
80005cbc:	cc22                	sw	s0,24(sp)
80005cbe:	ca26                	sw	s1,20(sp)
80005cc0:	c84a                	sw	s2,16(sp)
80005cc2:	c64e                	sw	s3,12(sp)
80005cc4:	892e                	mv	s2,a1
80005cc6:	84aa                	mv	s1,a0
80005cc8:	00160413          	addi	s0,a2,1
80005ccc:	4985                	li	s3,1
80005cce:	8526                	mv	a0,s1
80005cd0:	85ca                	mv	a1,s2
80005cd2:	3705                	jal	80005bf2 <__SEGGER_RTL_putc>
80005cd4:	147d                	addi	s0,s0,-1
80005cd6:	fe89ece3          	bltu	s3,s0,80005cce <__SEGGER_RTL_print_padding+0x1a>
80005cda:	40f2                	lw	ra,28(sp)
80005cdc:	4462                	lw	s0,24(sp)
80005cde:	44d2                	lw	s1,20(sp)
80005ce0:	4942                	lw	s2,16(sp)
80005ce2:	49b2                	lw	s3,12(sp)
80005ce4:	6105                	addi	sp,sp,32
80005ce6:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_pre_padding:

80005ce8 <__SEGGER_RTL_pre_padding>:
80005ce8:	0105f693          	andi	a3,a1,16
80005cec:	e699                	bnez	a3,80005cfa <__SEGGER_RTL_pre_padding+0x12>
80005cee:	2005f593          	andi	a1,a1,512
80005cf2:	c589                	beqz	a1,80005cfc <__SEGGER_RTL_pre_padding+0x14>
80005cf4:	03000593          	li	a1,48
80005cf8:	bf75                	j	80005cb4 <__SEGGER_RTL_print_padding>
80005cfa:	8082                	ret
80005cfc:	02000593          	li	a1,32
80005d00:	bf55                	j	80005cb4 <__SEGGER_RTL_print_padding>

Disassembly of section .text.libc.vfprintf:

80005d02 <vfprintf>:
80005d02:	1141                	addi	sp,sp,-16
80005d04:	c606                	sw	ra,12(sp)
80005d06:	c422                	sw	s0,8(sp)
80005d08:	c226                	sw	s1,4(sp)
80005d0a:	c04a                	sw	s2,0(sp)
80005d0c:	8932                	mv	s2,a2
80005d0e:	84ae                	mv	s1,a1
80005d10:	842a                	mv	s0,a0
80005d12:	7d3030ef          	jal	80009ce4 <__SEGGER_RTL_current_locale>
80005d16:	85aa                	mv	a1,a0
80005d18:	8522                	mv	a0,s0
80005d1a:	8626                	mv	a2,s1
80005d1c:	86ca                	mv	a3,s2
80005d1e:	40b2                	lw	ra,12(sp)
80005d20:	4422                	lw	s0,8(sp)
80005d22:	4492                	lw	s1,4(sp)
80005d24:	4902                	lw	s2,0(sp)
80005d26:	0141                	addi	sp,sp,16
80005d28:	a009                	j	80005d2a <vfprintf_l>

Disassembly of section .text.libc.vfprintf_l:

80005d2a <vfprintf_l>:
80005d2a:	308032ef          	jal	t0,80009032 <__riscv_save_10>
80005d2e:	7179                	addi	sp,sp,-48
80005d30:	1080                	addi	s0,sp,96
80005d32:	8936                	mv	s2,a3
80005d34:	89b2                	mv	s3,a2
80005d36:	8a2e                	mv	s4,a1
80005d38:	8aaa                	mv	s5,a0
80005d3a:	2a6030ef          	jal	80008fe0 <__SEGGER_RTL_X_file_bufsize>
80005d3e:	8baa                	mv	s7,a0
80005d40:	8b0a                	mv	s6,sp
80005d42:	053d                	addi	a0,a0,15
80005d44:	9941                	andi	a0,a0,-16
80005d46:	40a104b3          	sub	s1,sp,a0
80005d4a:	8126                	mv	sp,s1
80005d4c:	fa840513          	addi	a0,s0,-88
80005d50:	02400613          	li	a2,36
80005d54:	4581                	li	a1,0
80005d56:	6bf030ef          	jal	80009c14 <memset>
80005d5a:	80000537          	lui	a0,0x80000
80005d5e:	800065b7          	lui	a1,0x80006
80005d62:	d9658593          	addi	a1,a1,-618 # 80005d96 <__SEGGER_RTL_stream_write>
80005d66:	157d                	addi	a0,a0,-1 # 7fffffff <_extram_size+0x7dffffff>
80005d68:	faa42623          	sw	a0,-84(s0)
80005d6c:	fa942c23          	sw	s1,-72(s0)
80005d70:	fd742023          	sw	s7,-64(s0)
80005d74:	fd442223          	sw	s4,-60(s0)
80005d78:	fcb42423          	sw	a1,-56(s0)
80005d7c:	fd542623          	sw	s5,-52(s0)
80005d80:	fa840513          	addi	a0,s0,-88
80005d84:	85ce                	mv	a1,s3
80005d86:	864a                	mv	a2,s2
80005d88:	2091                	jal	80005dcc <__SEGGER_RTL_vfprintf>
80005d8a:	815a                	mv	sp,s6
80005d8c:	fa040113          	addi	sp,s0,-96
80005d90:	6145                	addi	sp,sp,48
80005d92:	2d20306f          	j	80009064 <__riscv_restore_8>

Disassembly of section .text.libc.__SEGGER_RTL_stream_write:

80005d96 <__SEGGER_RTL_stream_write>:
80005d96:	5154                	lw	a3,36(a0)
80005d98:	852e                	mv	a0,a1
80005d9a:	4585                	li	a1,1
80005d9c:	3960306f          	j	80009132 <fwrite>

Disassembly of section .text.libc.printf:

80005da0 <printf>:
80005da0:	7179                	addi	sp,sp,-48
80005da2:	c606                	sw	ra,12(sp)
80005da4:	82aa                	mv	t0,a0
80005da6:	d23e                	sw	a5,36(sp)
80005da8:	d442                	sw	a6,40(sp)
80005daa:	d646                	sw	a7,44(sp)
80005dac:	01200537          	lui	a0,0x1200
80005db0:	04852503          	lw	a0,72(a0) # 1200048 <stdout>
80005db4:	ca2e                	sw	a1,20(sp)
80005db6:	cc32                	sw	a2,24(sp)
80005db8:	ce36                	sw	a3,28(sp)
80005dba:	d03a                	sw	a4,32(sp)
80005dbc:	084c                	addi	a1,sp,20
80005dbe:	c42e                	sw	a1,8(sp)
80005dc0:	0850                	addi	a2,sp,20
80005dc2:	8596                	mv	a1,t0
80005dc4:	3f3d                	jal	80005d02 <vfprintf>
80005dc6:	40b2                	lw	ra,12(sp)
80005dc8:	6145                	addi	sp,sp,48
80005dca:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_vfprintf_short_float_long:

80005dcc <__SEGGER_RTL_vfprintf>:
80005dcc:	25e032ef          	jal	t0,8000902a <__riscv_save_12>
80005dd0:	7119                	addi	sp,sp,-128
80005dd2:	fea2                	fsw	fs0,124(sp)
80005dd4:	fca6                	fsw	fs1,120(sp)
80005dd6:	faca                	fsw	fs2,116(sp)
80005dd8:	f8ce                	fsw	fs3,112(sp)
80005dda:	f6d2                	fsw	fs4,108(sp)
80005ddc:	f4d6                	fsw	fs5,104(sp)
80005dde:	f2da                	fsw	fs6,100(sp)
80005de0:	f0de                	fsw	fs7,96(sp)
80005de2:	8cae                	mv	s9,a1
80005de4:	89aa                	mv	s3,a0
80005de6:	448d                	li	s1,3
80005de8:	00052023          	sw	zero,0(a0)
80005dec:	4d41                	li	s10,16
80005dee:	05e00c13          	li	s8,94
80005df2:	4929                	li	s2,10
80005df4:	f00009d3          	fmv.w.x	fs3,zero
80005df8:	66666537          	lui	a0,0x66666
80005dfc:	41200437          	lui	s0,0x41200
80005e00:	3f8006b7          	lui	a3,0x3f800
80005e04:	777d                	lui	a4,0xfffff
80005e06:	555557b7          	lui	a5,0x55555
80005e0a:	c501aa07          	flw	fs4,-944(gp) # 800034e8 <.Lmerged_single>
80005e0e:	f0040453          	fmv.w.x	fs0,s0
80005e12:	42c805b7          	lui	a1,0x42c80
80005e16:	f0068ad3          	fmv.w.x	fs5,a3
80005e1a:	51eb86b7          	lui	a3,0x51eb8
80005e1e:	f0058b53          	fmv.w.x	fs6,a1
80005e22:	3f0005b7          	lui	a1,0x3f000
80005e26:	f0058bd3          	fmv.w.x	fs7,a1
80005e2a:	000205b7          	lui	a1,0x20
80005e2e:	66750513          	addi	a0,a0,1639 # 66666667 <_extram_size+0x64666667>
80005e32:	cc2a                	sw	a0,24(sp)
80005e34:	7ff70513          	addi	a0,a4,2047 # fffff7ff <__AHB_SRAM_segment_end__+0xfdf77ff>
80005e38:	ca2a                	sw	a0,20(sp)
80005e3a:	55678513          	addi	a0,a5,1366 # 55555556 <_extram_size+0x53555556>
80005e3e:	c42a                	sw	a0,8(sp)
80005e40:	51f68513          	addi	a0,a3,1311 # 51eb851f <_extram_size+0x4feb851f>
80005e44:	c82a                	sw	a0,16(sp)
80005e46:	02158513          	addi	a0,a1,33 # 20021 <__AHB_SRAM_segment_size__+0x18021>
80005e4a:	ce2a                	sw	a0,28(sp)
80005e4c:	04aa                	slli	s1,s1,0xa
80005e4e:	d026                	sw	s1,32(sp)
80005e50:	84b2                	mv	s1,a2
80005e52:	4505                	li	a0,1
80005e54:	052e                	slli	a0,a0,0xb
80005e56:	c62a                	sw	a0,12(sp)
80005e58:	af418d93          	addi	s11,gp,-1292 # 8000338c <.LJTI0_0>
80005e5c:	000cc583          	lbu	a1,0(s9)
80005e60:	02500513          	li	a0,37
80005e64:	00a58863          	beq	a1,a0,80005e74 <__SEGGER_RTL_vfprintf+0xa8>
80005e68:	4c058be3          	beqz	a1,80006b3e <__SEGGER_RTL_vfprintf+0xd72>
80005e6c:	0c85                	addi	s9,s9,1
80005e6e:	854e                	mv	a0,s3
80005e70:	3349                	jal	80005bf2 <__SEGGER_RTL_putc>
80005e72:	b7ed                	j	80005e5c <__SEGGER_RTL_vfprintf+0x90>
80005e74:	4b01                	li	s6,0
80005e76:	0c8d                	addi	s9,s9,3
80005e78:	ffecc503          	lbu	a0,-2(s9)
80005e7c:	fe050593          	addi	a1,a0,-32
80005e80:	00bd6b63          	bltu	s10,a1,80005e96 <__SEGGER_RTL_vfprintf+0xca>
80005e84:	058a                	slli	a1,a1,0x2
80005e86:	95ee                	add	a1,a1,s11
80005e88:	4190                	lw	a2,0(a1)
80005e8a:	08000593          	li	a1,128
80005e8e:	8602                	jr	a2
80005e90:	04000593          	li	a1,64
80005e94:	a831                	j	80005eb0 <__SEGGER_RTL_vfprintf+0xe4>
80005e96:	03851163          	bne	a0,s8,80005eb8 <__SEGGER_RTL_vfprintf+0xec>
80005e9a:	6585                	lui	a1,0x1
80005e9c:	a811                	j	80005eb0 <__SEGGER_RTL_vfprintf+0xe4>
80005e9e:	45c1                	li	a1,16
80005ea0:	a801                	j	80005eb0 <__SEGGER_RTL_vfprintf+0xe4>
80005ea2:	20000593          	li	a1,512
80005ea6:	a029                	j	80005eb0 <__SEGGER_RTL_vfprintf+0xe4>
80005ea8:	65a1                	lui	a1,0x8
80005eaa:	a019                	j	80005eb0 <__SEGGER_RTL_vfprintf+0xe4>
80005eac:	02000593          	li	a1,32
80005eb0:	00bb6b33          	or	s6,s6,a1
80005eb4:	0c85                	addi	s9,s9,1
80005eb6:	b7c9                	j	80005e78 <__SEGGER_RTL_vfprintf+0xac>
80005eb8:	fd050593          	addi	a1,a0,-48
80005ebc:	0ff5f593          	zext.b	a1,a1
80005ec0:	1cfd                	addi	s9,s9,-1
80005ec2:	4625                	li	a2,9
80005ec4:	04b66263          	bltu	a2,a1,80005f08 <__SEGGER_RTL_vfprintf+0x13c>
80005ec8:	4581                	li	a1,0
80005eca:	0ff57613          	zext.b	a2,a0
80005ece:	000cc503          	lbu	a0,0(s9)
80005ed2:	032585b3          	mul	a1,a1,s2
80005ed6:	95b2                	add	a1,a1,a2
80005ed8:	fd058593          	addi	a1,a1,-48 # 7fd0 <__FLASH_segment_used_size__+0x9d8>
80005edc:	fd050613          	addi	a2,a0,-48
80005ee0:	0ff67613          	zext.b	a2,a2
80005ee4:	0c85                	addi	s9,s9,1
80005ee6:	ff2662e3          	bltu	a2,s2,80005eca <__SEGGER_RTL_vfprintf+0xfe>
80005eea:	a005                	j	80005f0a <__SEGGER_RTL_vfprintf+0x13e>
80005eec:	408c                	lw	a1,0(s1)
80005eee:	0491                	addi	s1,s1,4
80005ef0:	fffcc503          	lbu	a0,-1(s9)
80005ef4:	01b5d693          	srli	a3,a1,0x1b
80005ef8:	8ac1                	andi	a3,a3,16
80005efa:	0166eb33          	or	s6,a3,s6
80005efe:	41f5d693          	srai	a3,a1,0x1f
80005f02:	8db5                	xor	a1,a1,a3
80005f04:	8d95                	sub	a1,a1,a3
80005f06:	a011                	j	80005f0a <__SEGGER_RTL_vfprintf+0x13e>
80005f08:	4581                	li	a1,0
80005f0a:	02e00613          	li	a2,46
80005f0e:	00c51f63          	bne	a0,a2,80005f2c <__SEGGER_RTL_vfprintf+0x160>
80005f12:	000cc503          	lbu	a0,0(s9)
80005f16:	02a00613          	li	a2,42
80005f1a:	00c51b63          	bne	a0,a2,80005f30 <__SEGGER_RTL_vfprintf+0x164>
80005f1e:	0004aa83          	lw	s5,0(s1)
80005f22:	001cc503          	lbu	a0,1(s9)
80005f26:	0491                	addi	s1,s1,4
80005f28:	0c89                	addi	s9,s9,2
80005f2a:	a825                	j	80005f62 <__SEGGER_RTL_vfprintf+0x196>
80005f2c:	4a81                	li	s5,0
80005f2e:	a099                	j	80005f74 <__SEGGER_RTL_vfprintf+0x1a8>
80005f30:	fd050613          	addi	a2,a0,-48
80005f34:	0ff67613          	zext.b	a2,a2
80005f38:	0c85                	addi	s9,s9,1
80005f3a:	4a81                	li	s5,0
80005f3c:	46a5                	li	a3,9
80005f3e:	02c6e963          	bltu	a3,a2,80005f70 <__SEGGER_RTL_vfprintf+0x1a4>
80005f42:	0ff57613          	zext.b	a2,a0
80005f46:	000cc503          	lbu	a0,0(s9)
80005f4a:	032a86b3          	mul	a3,s5,s2
80005f4e:	9636                	add	a2,a2,a3
80005f50:	fd060a93          	addi	s5,a2,-48
80005f54:	fd050613          	addi	a2,a0,-48
80005f58:	0ff67613          	zext.b	a2,a2
80005f5c:	0c85                	addi	s9,s9,1
80005f5e:	ff2662e3          	bltu	a2,s2,80005f42 <__SEGGER_RTL_vfprintf+0x176>
80005f62:	fffac613          	not	a2,s5
80005f66:	827d                	srli	a2,a2,0x1f
80005f68:	0622                	slli	a2,a2,0x8
80005f6a:	00cb6b33          	or	s6,s6,a2
80005f6e:	a019                	j	80005f74 <__SEGGER_RTL_vfprintf+0x1a8>
80005f70:	100b6b13          	ori	s6,s6,256
80005f74:	f9850613          	addi	a2,a0,-104
80005f78:	00761693          	slli	a3,a2,0x7
80005f7c:	0662                	slli	a2,a2,0x18
80005f7e:	8265                	srli	a2,a2,0x19
80005f80:	8e55                	or	a2,a2,a3
80005f82:	0ff67613          	zext.b	a2,a2
80005f86:	46a5                	li	a3,9
80005f88:	04c6ef63          	bltu	a3,a2,80005fe6 <__SEGGER_RTL_vfprintf+0x21a>
80005f8c:	060a                	slli	a2,a2,0x2
80005f8e:	b3818693          	addi	a3,gp,-1224 # 800033d0 <.LJTI0_1>
80005f92:	9636                	add	a2,a2,a3
80005f94:	4210                	lw	a2,0(a2)
80005f96:	8602                	jr	a2
80005f98:	000cc503          	lbu	a0,0(s9)
80005f9c:	0c85                	addi	s9,s9,1
80005f9e:	a0a1                	j	80005fe6 <__SEGGER_RTL_vfprintf+0x21a>
80005fa0:	000cc503          	lbu	a0,0(s9)
80005fa4:	06c00613          	li	a2,108
80005fa8:	02c51863          	bne	a0,a2,80005fd8 <__SEGGER_RTL_vfprintf+0x20c>
80005fac:	001cc503          	lbu	a0,1(s9)
80005fb0:	0c89                	addi	s9,s9,2
80005fb2:	a005                	j	80005fd2 <__SEGGER_RTL_vfprintf+0x206>
80005fb4:	000cc503          	lbu	a0,0(s9)
80005fb8:	06800613          	li	a2,104
80005fbc:	02c51263          	bne	a0,a2,80005fe0 <__SEGGER_RTL_vfprintf+0x214>
80005fc0:	001cc503          	lbu	a0,1(s9)
80005fc4:	0c89                	addi	s9,s9,2
80005fc6:	008b6b13          	ori	s6,s6,8
80005fca:	a831                	j	80005fe6 <__SEGGER_RTL_vfprintf+0x21a>
80005fcc:	000cc503          	lbu	a0,0(s9)
80005fd0:	0c85                	addi	s9,s9,1
80005fd2:	002b6b13          	ori	s6,s6,2
80005fd6:	a801                	j	80005fe6 <__SEGGER_RTL_vfprintf+0x21a>
80005fd8:	0c85                	addi	s9,s9,1
80005fda:	001b6b13          	ori	s6,s6,1
80005fde:	a021                	j	80005fe6 <__SEGGER_RTL_vfprintf+0x21a>
80005fe0:	0c85                	addi	s9,s9,1
80005fe2:	004b6b13          	ori	s6,s6,4
80005fe6:	00b02633          	sgtz	a2,a1
80005fea:	40c00633          	neg	a2,a2
80005fee:	00b67bb3          	and	s7,a2,a1
80005ff2:	04600593          	li	a1,70
80005ff6:	02a5d263          	bge	a1,a0,8000601a <__SEGGER_RTL_vfprintf+0x24e>
80005ffa:	f9d50593          	addi	a1,a0,-99
80005ffe:	4655                	li	a2,21
80006000:	04b66863          	bltu	a2,a1,80006050 <__SEGGER_RTL_vfprintf+0x284>
80006004:	058a                	slli	a1,a1,0x2
80006006:	b6018613          	addi	a2,gp,-1184 # 800033f8 <.LJTI0_2>
8000600a:	95b2                	add	a1,a1,a2
8000600c:	418c                	lw	a1,0(a1)
8000600e:	8582                	jr	a1
80006010:	d402                	sw	zero,40(sp)
80006012:	6591                	lui	a1,0x4
80006014:	00bb6a33          	or	s4,s6,a1
80006018:	a231                	j	80006124 <__SEGGER_RTL_vfprintf+0x358>
8000601a:	04400593          	li	a1,68
8000601e:	02a5d263          	bge	a1,a0,80006042 <__SEGGER_RTL_vfprintf+0x276>
80006022:	04500593          	li	a1,69
80006026:	04b50863          	beq	a0,a1,80006076 <__SEGGER_RTL_vfprintf+0x2aa>
8000602a:	04600593          	li	a1,70
8000602e:	e2b517e3          	bne	a0,a1,80005e5c <__SEGGER_RTL_vfprintf+0x90>
80006032:	6509                	lui	a0,0x2
80006034:	00ab6b33          	or	s6,s6,a0
80006038:	85a6                	mv	a1,s1
8000603a:	5502                	lw	a0,32(sp)
8000603c:	c0050513          	addi	a0,a0,-1024 # 1c00 <__NOR_CFG_OPTION_segment_size__+0x1000>
80006040:	accd                	j	80006332 <__SEGGER_RTL_vfprintf+0x566>
80006042:	02500593          	li	a1,37
80006046:	5ab51063          	bne	a0,a1,800065e6 <__SEGGER_RTL_vfprintf+0x81a>
8000604a:	02500593          	li	a1,37
8000604e:	b505                	j	80005e6e <__SEGGER_RTL_vfprintf+0xa2>
80006050:	04700593          	li	a1,71
80006054:	2cb50a63          	beq	a0,a1,80006328 <__SEGGER_RTL_vfprintf+0x55c>
80006058:	05800593          	li	a1,88
8000605c:	e0b510e3          	bne	a0,a1,80005e5c <__SEGGER_RTL_vfprintf+0x90>
80006060:	6589                	lui	a1,0x2
80006062:	00bb6b33          	or	s6,s6,a1
80006066:	07800593          	li	a1,120
8000606a:	08b50f63          	beq	a0,a1,80006108 <__SEGGER_RTL_vfprintf+0x33c>
8000606e:	658d                	lui	a1,0x3
80006070:	05858593          	addi	a1,a1,88 # 3058 <__BOOT_HEADER_segment_size__+0x1058>
80006074:	a869                	j	8000610e <__SEGGER_RTL_vfprintf+0x342>
80006076:	6509                	lui	a0,0x2
80006078:	00ab6b33          	or	s6,s6,a0
8000607c:	85a6                	mv	a1,s1
8000607e:	400b6493          	ori	s1,s6,1024
80006082:	ac55                	j	80006336 <__SEGGER_RTL_vfprintf+0x56a>
80006084:	100b7593          	andi	a1,s6,256
80006088:	c199                	beqz	a1,8000608e <__SEGGER_RTL_vfprintf+0x2c2>
8000608a:	dffb7b13          	andi	s6,s6,-513
8000608e:	d402                	sw	zero,40(sp)
80006090:	8a5a                	mv	s4,s6
80006092:	a849                	j	80006124 <__SEGGER_RTL_vfprintf+0x358>
80006094:	d25e                	sw	s7,36(sp)
80006096:	4b81                	li	s7,0
80006098:	0004ac03          	lw	s8,0(s1)
8000609c:	0491                	addi	s1,s1,4
8000609e:	018b1593          	slli	a1,s6,0x18
800060a2:	85fd                	srai	a1,a1,0x1f
800060a4:	0235f593          	andi	a1,a1,35
800060a8:	d42e                	sw	a1,40(sp)
800060aa:	100b6a13          	ori	s4,s6,256
800060ae:	4aa1                	li	s5,8
800060b0:	ac31                	j	800062cc <__SEGGER_RTL_vfprintf+0x500>
800060b2:	8aa6                	mv	s5,s1
800060b4:	0004c483          	lbu	s1,0(s1)
800060b8:	0a91                	addi	s5,s5,4
800060ba:	fffb8a13          	addi	s4,s7,-1
800060be:	854e                	mv	a0,s3
800060c0:	85da                	mv	a1,s6
800060c2:	8652                	mv	a2,s4
800060c4:	3115                	jal	80005ce8 <__SEGGER_RTL_pre_padding>
800060c6:	854e                	mv	a0,s3
800060c8:	85a6                	mv	a1,s1
800060ca:	3625                	jal	80005bf2 <__SEGGER_RTL_putc>
800060cc:	84d6                	mv	s1,s5
800060ce:	a649                	j	80006450 <__SEGGER_RTL_vfprintf+0x684>
800060d0:	4088                	lw	a0,0(s1)
800060d2:	008b7593          	andi	a1,s6,8
800060d6:	50059b63          	bnez	a1,800065ec <__SEGGER_RTL_vfprintf+0x820>
800060da:	0009a583          	lw	a1,0(s3)
800060de:	002b7413          	andi	s0,s6,2
800060e2:	54041c63          	bnez	s0,8000663a <__SEGGER_RTL_vfprintf+0x86e>
800060e6:	c10c                	sw	a1,0(a0)
800060e8:	aba1                	j	80006640 <__SEGGER_RTL_vfprintf+0x874>
800060ea:	4088                	lw	a0,0(s1)
800060ec:	0491                	addi	s1,s1,4
800060ee:	ae11                	j	80006402 <__SEGGER_RTL_vfprintf+0x636>
800060f0:	100b7593          	andi	a1,s6,256
800060f4:	8a5a                	mv	s4,s6
800060f6:	c199                	beqz	a1,800060fc <__SEGGER_RTL_vfprintf+0x330>
800060f8:	dffb7a13          	andi	s4,s6,-513
800060fc:	0b62                	slli	s6,s6,0x18
800060fe:	405b5593          	srai	a1,s6,0x5
80006102:	81f9                	srli	a1,a1,0x1e
80006104:	0592                	slli	a1,a1,0x4
80006106:	a831                	j	80006122 <__SEGGER_RTL_vfprintf+0x356>
80006108:	658d                	lui	a1,0x3
8000610a:	07858593          	addi	a1,a1,120 # 3078 <__BOOT_HEADER_segment_size__+0x1078>
8000610e:	100b7613          	andi	a2,s6,256
80006112:	8a5a                	mv	s4,s6
80006114:	c219                	beqz	a2,8000611a <__SEGGER_RTL_vfprintf+0x34e>
80006116:	dffb7a13          	andi	s4,s6,-513
8000611a:	0b62                	slli	s6,s6,0x18
8000611c:	41fb5613          	srai	a2,s6,0x1f
80006120:	8df1                	and	a1,a1,a2
80006122:	d42e                	sw	a1,40(sp)
80006124:	002a7613          	andi	a2,s4,2
80006128:	011a1693          	slli	a3,s4,0x11
8000612c:	004a7593          	andi	a1,s4,4
80006130:	d25e                	sw	s7,36(sp)
80006132:	0006c663          	bltz	a3,8000613e <__SEGGER_RTL_vfprintf+0x372>
80006136:	e20d                	bnez	a2,80006158 <__SEGGER_RTL_vfprintf+0x38c>
80006138:	00448693          	addi	a3,s1,4
8000613c:	a02d                	j	80006166 <__SEGGER_RTL_vfprintf+0x39a>
8000613e:	e229                	bnez	a2,80006180 <__SEGGER_RTL_vfprintf+0x3b4>
80006140:	0004ac03          	lw	s8,0(s1)
80006144:	00448693          	addi	a3,s1,4
80006148:	41fc5b93          	srai	s7,s8,0x1f
8000614c:	c5a1                	beqz	a1,80006194 <__SEGGER_RTL_vfprintf+0x3c8>
8000614e:	010c1593          	slli	a1,s8,0x10
80006152:	4105dc13          	srai	s8,a1,0x10
80006156:	a0b1                	j	800061a2 <__SEGGER_RTL_vfprintf+0x3d6>
80006158:	00748613          	addi	a2,s1,7
8000615c:	ff867493          	andi	s1,a2,-8
80006160:	40d0                	lw	a2,4(s1)
80006162:	00848693          	addi	a3,s1,8
80006166:	0004ac03          	lw	s8,0(s1)
8000616a:	e9a9                	bnez	a1,800061bc <__SEGGER_RTL_vfprintf+0x3f0>
8000616c:	008a7593          	andi	a1,s4,8
80006170:	c199                	beqz	a1,80006176 <__SEGGER_RTL_vfprintf+0x3aa>
80006172:	0ffc7c13          	zext.b	s8,s8
80006176:	818d                	srli	a1,a1,0x3
80006178:	15fd                	addi	a1,a1,-1
8000617a:	00c5fbb3          	and	s7,a1,a2
8000617e:	a095                	j	800061e2 <__SEGGER_RTL_vfprintf+0x416>
80006180:	00748613          	addi	a2,s1,7
80006184:	9a61                	andi	a2,a2,-8
80006186:	00062c03          	lw	s8,0(a2)
8000618a:	00462b83          	lw	s7,4(a2)
8000618e:	00860693          	addi	a3,a2,8
80006192:	fdd5                	bnez	a1,8000614e <__SEGGER_RTL_vfprintf+0x382>
80006194:	008a7593          	andi	a1,s4,8
80006198:	c599                	beqz	a1,800061a6 <__SEGGER_RTL_vfprintf+0x3da>
8000619a:	018c1593          	slli	a1,s8,0x18
8000619e:	4185dc13          	srai	s8,a1,0x18
800061a2:	41f5db93          	srai	s7,a1,0x1f
800061a6:	020bc063          	bltz	s7,800061c6 <__SEGGER_RTL_vfprintf+0x3fa>
800061aa:	020a7593          	andi	a1,s4,32
800061ae:	e59d                	bnez	a1,800061dc <__SEGGER_RTL_vfprintf+0x410>
800061b0:	040a7593          	andi	a1,s4,64
800061b4:	c59d                	beqz	a1,800061e2 <__SEGGER_RTL_vfprintf+0x416>
800061b6:	02000593          	li	a1,32
800061ba:	a01d                	j	800061e0 <__SEGGER_RTL_vfprintf+0x414>
800061bc:	4b81                	li	s7,0
800061be:	0c42                	slli	s8,s8,0x10
800061c0:	010c5c13          	srli	s8,s8,0x10
800061c4:	a839                	j	800061e2 <__SEGGER_RTL_vfprintf+0x416>
800061c6:	018035b3          	snez	a1,s8
800061ca:	41800c33          	neg	s8,s8
800061ce:	41700633          	neg	a2,s7
800061d2:	40b60bb3          	sub	s7,a2,a1
800061d6:	02d00593          	li	a1,45
800061da:	a019                	j	800061e0 <__SEGGER_RTL_vfprintf+0x414>
800061dc:	02b00593          	li	a1,43
800061e0:	d42e                	sw	a1,40(sp)
800061e2:	100a7593          	andi	a1,s4,256
800061e6:	c199                	beqz	a1,800061ec <__SEGGER_RTL_vfprintf+0x420>
800061e8:	dffa7a13          	andi	s4,s4,-513
800061ec:	100a7593          	andi	a1,s4,256
800061f0:	e191                	bnez	a1,800061f4 <__SEGGER_RTL_vfprintf+0x428>
800061f2:	4a85                	li	s5,1
800061f4:	f9c50593          	addi	a1,a0,-100 # 1f9c <__NOR_CFG_OPTION_segment_size__+0x139c>
800061f8:	4651                	li	a2,20
800061fa:	0cb66463          	bltu	a2,a1,800062c2 <__SEGGER_RTL_vfprintf+0x4f6>
800061fe:	4672                	lw	a2,28(sp)
80006200:	00b65633          	srl	a2,a2,a1
80006204:	8a05                	andi	a2,a2,1
80006206:	ea31                	bnez	a2,8000625a <__SEGGER_RTL_vfprintf+0x48e>
80006208:	00101637          	lui	a2,0x101
8000620c:	00b65633          	srl	a2,a2,a1
80006210:	8a05                	andi	a2,a2,1
80006212:	ee45                	bnez	a2,800062ca <__SEGGER_RTL_vfprintf+0x4fe>
80006214:	462d                	li	a2,11
80006216:	0ac59663          	bne	a1,a2,800062c2 <__SEGGER_RTL_vfprintf+0x4f6>
8000621a:	8736                	mv	a4,a3
8000621c:	4b01                	li	s6,0
8000621e:	017c6533          	or	a0,s8,s7
80006222:	c915                	beqz	a0,80006256 <__SEGGER_RTL_vfprintf+0x48a>
80006224:	003c5513          	srli	a0,s8,0x3
80006228:	01db9593          	slli	a1,s7,0x1d
8000622c:	8dc9                	or	a1,a1,a0
8000622e:	04610513          	addi	a0,sp,70
80006232:	007c7613          	andi	a2,s8,7
80006236:	8c2e                	mv	s8,a1
80006238:	0b05                	addi	s6,s6,1
8000623a:	003bdb93          	srli	s7,s7,0x3
8000623e:	818d                	srli	a1,a1,0x3
80006240:	03060613          	addi	a2,a2,48 # 101030 <__AXI_SRAM_segment_size__+0x81030>
80006244:	017c66b3          	or	a3,s8,s7
80006248:	00c50023          	sb	a2,0(a0)
8000624c:	01db9613          	slli	a2,s7,0x1d
80006250:	8dd1                	or	a1,a1,a2
80006252:	0505                	addi	a0,a0,1
80006254:	fef9                	bnez	a3,80006232 <__SEGGER_RTL_vfprintf+0x466>
80006256:	d63a                	sw	a4,44(sp)
80006258:	aca5                	j	800064d0 <__SEGGER_RTL_vfprintf+0x704>
8000625a:	d636                	sw	a3,44(sp)
8000625c:	017c6533          	or	a0,s8,s7
80006260:	c171                	beqz	a0,80006324 <__SEGGER_RTL_vfprintf+0x558>
80006262:	4b01                	li	s6,0
80006264:	6521                	lui	a0,0x8
80006266:	00aa74b3          	and	s1,s4,a0
8000626a:	c085                	beqz	s1,8000628a <__SEGGER_RTL_vfprintf+0x4be>
8000626c:	003b7513          	andi	a0,s6,3
80006270:	458d                	li	a1,3
80006272:	00b51c63          	bne	a0,a1,8000628a <__SEGGER_RTL_vfprintf+0x4be>
80006276:	04610413          	addi	s0,sp,70
8000627a:	01640533          	add	a0,s0,s6
8000627e:	02c00593          	li	a1,44
80006282:	00b50023          	sb	a1,0(a0) # 8000 <__AHB_SRAM_segment_size__>
80006286:	0b05                	addi	s6,s6,1
80006288:	a019                	j	8000628e <__SEGGER_RTL_vfprintf+0x4c2>
8000628a:	04610413          	addi	s0,sp,70
8000628e:	4629                	li	a2,10
80006290:	8562                	mv	a0,s8
80006292:	85de                	mv	a1,s7
80006294:	4681                	li	a3,0
80006296:	092030ef          	jal	80009328 <__udivdi3>
8000629a:	001bb613          	seqz	a2,s7
8000629e:	032506b3          	mul	a3,a0,s2
800062a2:	01640733          	add	a4,s0,s6
800062a6:	40dc06b3          	sub	a3,s8,a3
800062aa:	00ac3793          	sltiu	a5,s8,10
800062ae:	8e7d                	and	a2,a2,a5
800062b0:	0306e693          	ori	a3,a3,48
800062b4:	00d70023          	sb	a3,0(a4)
800062b8:	0b05                	addi	s6,s6,1
800062ba:	8c2a                	mv	s8,a0
800062bc:	8bae                	mv	s7,a1
800062be:	d655                	beqz	a2,8000626a <__SEGGER_RTL_vfprintf+0x49e>
800062c0:	ac01                	j	800064d0 <__SEGGER_RTL_vfprintf+0x704>
800062c2:	05800593          	li	a1,88
800062c6:	20b51363          	bne	a0,a1,800064cc <__SEGGER_RTL_vfprintf+0x700>
800062ca:	84b6                	mv	s1,a3
800062cc:	017c6533          	or	a0,s8,s7
800062d0:	d626                	sw	s1,44(sp)
800062d2:	c929                	beqz	a0,80006324 <__SEGGER_RTL_vfprintf+0x558>
800062d4:	012a1593          	slli	a1,s4,0x12
800062d8:	8000a537          	lui	a0,0x8000a
800062dc:	ef050513          	addi	a0,a0,-272 # 80009ef0 <__SEGGER_RTL_hex_lc>
800062e0:	0005d663          	bgez	a1,800062ec <__SEGGER_RTL_vfprintf+0x520>
800062e4:	8000a537          	lui	a0,0x8000a
800062e8:	ee050513          	addi	a0,a0,-288 # 80009ee0 <__SEGGER_RTL_hex_uc>
800062ec:	4b01                	li	s6,0
800062ee:	004c5593          	srli	a1,s8,0x4
800062f2:	01cb9613          	slli	a2,s7,0x1c
800062f6:	8e4d                	or	a2,a2,a1
800062f8:	04610593          	addi	a1,sp,70
800062fc:	00fc7693          	andi	a3,s8,15
80006300:	8c32                	mv	s8,a2
80006302:	004bdb93          	srli	s7,s7,0x4
80006306:	8211                	srli	a2,a2,0x4
80006308:	96aa                	add	a3,a3,a0
8000630a:	017c6733          	or	a4,s8,s7
8000630e:	0006c683          	lbu	a3,0(a3)
80006312:	01cb9793          	slli	a5,s7,0x1c
80006316:	8e5d                	or	a2,a2,a5
80006318:	0b05                	addi	s6,s6,1
8000631a:	00d58023          	sb	a3,0(a1)
8000631e:	0585                	addi	a1,a1,1
80006320:	ff71                	bnez	a4,800062fc <__SEGGER_RTL_vfprintf+0x530>
80006322:	a27d                	j	800064d0 <__SEGGER_RTL_vfprintf+0x704>
80006324:	4b01                	li	s6,0
80006326:	a26d                	j	800064d0 <__SEGGER_RTL_vfprintf+0x704>
80006328:	6509                	lui	a0,0x2
8000632a:	00ab6b33          	or	s6,s6,a0
8000632e:	85a6                	mv	a1,s1
80006330:	5502                	lw	a0,32(sp)
80006332:	00ab64b3          	or	s1,s6,a0
80006336:	0024f513          	andi	a0,s1,2
8000633a:	ed11                	bnez	a0,80006356 <__SEGGER_RTL_vfprintf+0x58a>
8000633c:	00758513          	addi	a0,a1,7
80006340:	ff857613          	andi	a2,a0,-8
80006344:	4208                	lw	a0,0(a2)
80006346:	424c                	lw	a1,4(a2)
80006348:	0621                	addi	a2,a2,8
8000634a:	d632                	sw	a2,44(sp)
8000634c:	d0aff0ef          	jal	80005856 <__truncdfsf2>
80006350:	20a504d3          	fmv.s	fs1,fa0
80006354:	a015                	j	80006378 <__SEGGER_RTL_vfprintf+0x5ac>
80006356:	842e                	mv	s0,a1
80006358:	4188                	lw	a0,0(a1)
8000635a:	410c                	lw	a1,0(a0)
8000635c:	4150                	lw	a2,4(a0)
8000635e:	4514                	lw	a3,8(a0)
80006360:	4558                	lw	a4,12(a0)
80006362:	0411                	addi	s0,s0,4 # 41200004 <_extram_size+0x3f200004>
80006364:	1808                	addi	a0,sp,48
80006366:	d82e                	sw	a1,48(sp)
80006368:	da32                	sw	a2,52(sp)
8000636a:	dc36                	sw	a3,56(sp)
8000636c:	de3a                	sw	a4,60(sp)
8000636e:	6d5020ef          	jal	80009242 <__trunctfsf2>
80006372:	20a504d3          	fmv.s	fs1,fa0
80006376:	d622                	sw	s0,44(sp)
80006378:	1004f513          	andi	a0,s1,256
8000637c:	e111                	bnez	a0,80006380 <__SEGGER_RTL_vfprintf+0x5b4>
8000637e:	4a99                	li	s5,6
80006380:	000a9863          	bnez	s5,80006390 <__SEGGER_RTL_vfprintf+0x5c4>
80006384:	5582                	lw	a1,32(sp)
80006386:	00b4f533          	and	a0,s1,a1
8000638a:	8d2d                	xor	a0,a0,a1
8000638c:	00153a93          	seqz	s5,a0
80006390:	20948553          	fmv.s	fa0,fs1
80006394:	d62ff0ef          	jal	800058f6 <__SEGGER_RTL_float32_isinf>
80006398:	c105                	beqz	a0,800063b8 <__SEGGER_RTL_vfprintf+0x5ec>
8000639a:	a1349553          	flt.s	a0,fs1,fs3
8000639e:	6589                	lui	a1,0x2
800063a0:	8de5                	and	a1,a1,s1
800063a2:	cd0d                	beqz	a0,800063dc <__SEGGER_RTL_vfprintf+0x610>
800063a4:	8000a537          	lui	a0,0x8000a
800063a8:	e4c50513          	addi	a0,a0,-436 # 80009e4c <.L.str.2>
800063ac:	c9a1                	beqz	a1,800063fc <__SEGGER_RTL_vfprintf+0x630>
800063ae:	8000a537          	lui	a0,0x8000a
800063b2:	e4750513          	addi	a0,a0,-441 # 80009e47 <.L.str.1>
800063b6:	a099                	j	800063fc <__SEGGER_RTL_vfprintf+0x630>
800063b8:	20948553          	fmv.s	fa0,fs1
800063bc:	d30ff0ef          	jal	800058ec <__SEGGER_RTL_float32_isnan>
800063c0:	c155                	beqz	a0,80006464 <__SEGGER_RTL_vfprintf+0x698>
800063c2:	01249593          	slli	a1,s1,0x12
800063c6:	8000a537          	lui	a0,0x8000a
800063ca:	f0450513          	addi	a0,a0,-252 # 80009f04 <.L.str.6>
800063ce:	0205d763          	bgez	a1,800063fc <__SEGGER_RTL_vfprintf+0x630>
800063d2:	8000a537          	lui	a0,0x8000a
800063d6:	f0050513          	addi	a0,a0,-256 # 80009f00 <.L.str.5>
800063da:	a00d                	j	800063fc <__SEGGER_RTL_vfprintf+0x630>
800063dc:	c591                	beqz	a1,800063e8 <__SEGGER_RTL_vfprintf+0x61c>
800063de:	8000a5b7          	lui	a1,0x8000a
800063e2:	e5158593          	addi	a1,a1,-431 # 80009e51 <.L.str.3>
800063e6:	a029                	j	800063f0 <__SEGGER_RTL_vfprintf+0x624>
800063e8:	8000a5b7          	lui	a1,0x8000a
800063ec:	e5658593          	addi	a1,a1,-426 # 80009e56 <.L.str.4>
800063f0:	00158513          	addi	a0,a1,1
800063f4:	0204f613          	andi	a2,s1,32
800063f8:	c211                	beqz	a2,800063fc <__SEGGER_RTL_vfprintf+0x630>
800063fa:	852e                	mv	a0,a1
800063fc:	eff4fb13          	andi	s6,s1,-257
80006400:	54b2                	lw	s1,44(sp)
80006402:	16118413          	addi	s0,gp,353 # 800039f9 <.L.str>
80006406:	c111                	beqz	a0,8000640a <__SEGGER_RTL_vfprintf+0x63e>
80006408:	842a                	mv	s0,a0
8000640a:	100b7513          	andi	a0,s6,256
8000640e:	e509                	bnez	a0,80006418 <__SEGGER_RTL_vfprintf+0x64c>
80006410:	8522                	mv	a0,s0
80006412:	06b030ef          	jal	80009c7c <strlen>
80006416:	a029                	j	80006420 <__SEGGER_RTL_vfprintf+0x654>
80006418:	8522                	mv	a0,s0
8000641a:	85d6                	mv	a1,s5
8000641c:	efaff0ef          	jal	80005b16 <strnlen>
80006420:	8aaa                	mv	s5,a0
80006422:	dffb7b13          	andi	s6,s6,-513
80006426:	40ab8a33          	sub	s4,s7,a0
8000642a:	854e                	mv	a0,s3
8000642c:	85da                	mv	a1,s6
8000642e:	8652                	mv	a2,s4
80006430:	3865                	jal	80005ce8 <__SEGGER_RTL_pre_padding>
80006432:	000a8f63          	beqz	s5,80006450 <__SEGGER_RTL_vfprintf+0x684>
80006436:	8ba6                	mv	s7,s1
80006438:	9aa2                	add	s5,s5,s0
8000643a:	00044583          	lbu	a1,0(s0)
8000643e:	00140493          	addi	s1,s0,1
80006442:	854e                	mv	a0,s3
80006444:	faeff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006448:	8426                	mv	s0,s1
8000644a:	ff5498e3          	bne	s1,s5,8000643a <__SEGGER_RTL_vfprintf+0x66e>
8000644e:	84de                	mv	s1,s7
80006450:	010b7413          	andi	s0,s6,16
80006454:	a00404e3          	beqz	s0,80005e5c <__SEGGER_RTL_vfprintf+0x90>
80006458:	02000593          	li	a1,32
8000645c:	854e                	mv	a0,s3
8000645e:	8652                	mv	a2,s4
80006460:	3891                	jal	80005cb4 <__SEGGER_RTL_print_padding>
80006462:	baed                	j	80005e5c <__SEGGER_RTL_vfprintf+0x90>
80006464:	20948553          	fmv.s	fa0,fs1
80006468:	c98ff0ef          	jal	80005900 <__SEGGER_RTL_float32_isnormal>
8000646c:	21398953          	fmv.s	fs2,fs3
80006470:	c119                	beqz	a0,80006476 <__SEGGER_RTL_vfprintf+0x6aa>
80006472:	20948953          	fmv.s	fs2,fs1
80006476:	21290553          	fmv.s	fa0,fs2
8000647a:	5e3020ef          	jal	8000925c <__SEGGER_RTL_float32_signbit>
8000647e:	842a                	mv	s0,a0
80006480:	212904d3          	fmv.s	fs1,fs2
80006484:	c119                	beqz	a0,8000648a <__SEGGER_RTL_vfprintf+0x6be>
80006486:	212914d3          	fneg.s	fs1,fs2
8000648a:	08e8                	addi	a0,sp,92
8000648c:	20948553          	fmv.s	fa0,fs1
80006490:	c7aff0ef          	jal	8000590a <frexpf>
80006494:	4576                	lw	a0,92(sp)
80006496:	00151593          	slli	a1,a0,0x1
8000649a:	952e                	add	a0,a0,a1
8000649c:	45e2                	lw	a1,24(sp)
8000649e:	02b51533          	mulh	a0,a0,a1
800064a2:	01f55593          	srli	a1,a0,0x1f
800064a6:	8509                	srai	a0,a0,0x2
800064a8:	952e                	add	a0,a0,a1
800064aa:	a13925d3          	feq.s	a1,fs2,fs3
800064ae:	ceaa                	sw	a0,92(sp)
800064b0:	0e059163          	bnez	a1,80006592 <__SEGGER_RTL_vfprintf+0x7c6>
800064b4:	0505                	addi	a0,a0,1
800064b6:	efeff0ef          	jal	80005bb4 <__SEGGER_RTL_pow10f>
800064ba:	a0951553          	flt.s	a0,fa0,fs1
800064be:	c161                	beqz	a0,8000657e <__SEGGER_RTL_vfprintf+0x7b2>
800064c0:	4576                	lw	a0,92(sp)
800064c2:	00150593          	addi	a1,a0,1
800064c6:	ceae                	sw	a1,92(sp)
800064c8:	0509                	addi	a0,a0,2
800064ca:	b7f5                	j	800064b6 <__SEGGER_RTL_vfprintf+0x6ea>
800064cc:	4b01                	li	s6,0
800064ce:	d636                	sw	a3,44(sp)
800064d0:	416a8533          	sub	a0,s5,s6
800064d4:	5ba2                	lw	s7,40(sp)
800064d6:	100bb593          	sltiu	a1,s7,256
800064da:	001bb613          	seqz	a2,s7
800064de:	15f9                	addi	a1,a1,-2
800064e0:	167d                	addi	a2,a2,-1
800064e2:	8df1                	and	a1,a1,a2
800064e4:	00a02633          	sgtz	a2,a0
800064e8:	40c004b3          	neg	s1,a2
800064ec:	8ce9                	and	s1,s1,a0
800064ee:	009b0533          	add	a0,s6,s1
800064f2:	5412                	lw	s0,36(sp)
800064f4:	8c09                	sub	s0,s0,a0
800064f6:	200a7513          	andi	a0,s4,512
800064fa:	00b40ab3          	add	s5,s0,a1
800064fe:	05e00c13          	li	s8,94
80006502:	e519                	bnez	a0,80006510 <__SEGGER_RTL_vfprintf+0x744>
80006504:	854e                	mv	a0,s3
80006506:	85d2                	mv	a1,s4
80006508:	8656                	mv	a2,s5
8000650a:	fdeff0ef          	jal	80005ce8 <__SEGGER_RTL_pre_padding>
8000650e:	4a81                	li	s5,0
80006510:	04510413          	addi	s0,sp,69
80006514:	10000513          	li	a0,256
80006518:	00abe863          	bltu	s7,a0,80006528 <__SEGGER_RTL_vfprintf+0x75c>
8000651c:	008bd593          	srli	a1,s7,0x8
80006520:	854e                	mv	a0,s3
80006522:	ed0ff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006526:	a019                	j	8000652c <__SEGGER_RTL_vfprintf+0x760>
80006528:	000b8663          	beqz	s7,80006534 <__SEGGER_RTL_vfprintf+0x768>
8000652c:	854e                	mv	a0,s3
8000652e:	85de                	mv	a1,s7
80006530:	ec2ff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006534:	854e                	mv	a0,s3
80006536:	85d2                	mv	a1,s4
80006538:	8656                	mv	a2,s5
8000653a:	faeff0ef          	jal	80005ce8 <__SEGGER_RTL_pre_padding>
8000653e:	03000593          	li	a1,48
80006542:	854e                	mv	a0,s3
80006544:	8626                	mv	a2,s1
80006546:	f6eff0ef          	jal	80005cb4 <__SEGGER_RTL_print_padding>
8000654a:	4b85                	li	s7,1
8000654c:	01605d63          	blez	s6,80006566 <__SEGGER_RTL_vfprintf+0x79a>
80006550:	84da                	mv	s1,s6
80006552:	01640533          	add	a0,s0,s6
80006556:	00054583          	lbu	a1,0(a0)
8000655a:	1b7d                	addi	s6,s6,-1
8000655c:	854e                	mv	a0,s3
8000655e:	e94ff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006562:	fe9be7e3          	bltu	s7,s1,80006550 <__SEGGER_RTL_vfprintf+0x784>
80006566:	010a7513          	andi	a0,s4,16
8000656a:	54b2                	lw	s1,44(sp)
8000656c:	8e0508e3          	beqz	a0,80005e5c <__SEGGER_RTL_vfprintf+0x90>
80006570:	02000593          	li	a1,32
80006574:	854e                	mv	a0,s3
80006576:	8656                	mv	a2,s5
80006578:	f3cff0ef          	jal	80005cb4 <__SEGGER_RTL_print_padding>
8000657c:	b0c5                	j	80005e5c <__SEGGER_RTL_vfprintf+0x90>
8000657e:	4576                	lw	a0,92(sp)
80006580:	e34ff0ef          	jal	80005bb4 <__SEGGER_RTL_pow10f>
80006584:	a0a49553          	flt.s	a0,fs1,fa0
80006588:	c509                	beqz	a0,80006592 <__SEGGER_RTL_vfprintf+0x7c6>
8000658a:	4576                	lw	a0,92(sp)
8000658c:	157d                	addi	a0,a0,-1
8000658e:	ceaa                	sw	a0,92(sp)
80006590:	bfc5                	j	80006580 <__SEGGER_RTL_vfprintf+0x7b4>
80006592:	00143513          	seqz	a0,s0
80006596:	157d                	addi	a0,a0,-1
80006598:	06057593          	andi	a1,a0,96
8000659c:	4576                	lw	a0,92(sp)
8000659e:	00b4eb33          	or	s6,s1,a1
800065a2:	5582                	lw	a1,32(sp)
800065a4:	00bb7433          	and	s0,s6,a1
800065a8:	40000593          	li	a1,1024
800065ac:	02b40563          	beq	s0,a1,800065d6 <__SEGGER_RTL_vfprintf+0x80a>
800065b0:	5582                	lw	a1,32(sp)
800065b2:	00b41763          	bne	s0,a1,800065c0 <__SEGGER_RTL_vfprintf+0x7f4>
800065b6:	03555063          	bge	a0,s5,800065d6 <__SEGGER_RTL_vfprintf+0x80a>
800065ba:	55ed                	li	a1,-5
800065bc:	00a5dd63          	bge	a1,a0,800065d6 <__SEGGER_RTL_vfprintf+0x80a>
800065c0:	400b7593          	andi	a1,s6,1024
800065c4:	080b7693          	andi	a3,s6,128
800065c8:	d436                	sw	a3,40(sp)
800065ca:	cdc5                	beqz	a1,80006682 <__SEGGER_RTL_vfprintf+0x8b6>
800065cc:	45b9                	li	a1,14
800065ce:	06a5dc63          	bge	a1,a0,80006646 <__SEGGER_RTL_vfprintf+0x87a>
800065d2:	4a81                	li	s5,0
800065d4:	a07d                	j	80006682 <__SEGGER_RTL_vfprintf+0x8b6>
800065d6:	02600593          	li	a1,38
800065da:	54b2                	lw	s1,44(sp)
800065dc:	00b51d63          	bne	a0,a1,800065f6 <__SEGGER_RTL_vfprintf+0x82a>
800065e0:	1944f4d3          	fdiv.s	fs1,fs1,fs4
800065e4:	a839                	j	80006602 <__SEGGER_RTL_vfprintf+0x836>
800065e6:	86051be3          	bnez	a0,80005e5c <__SEGGER_RTL_vfprintf+0x90>
800065ea:	a371                	j	80006b76 <__SEGGER_RTL_vfprintf+0xdaa>
800065ec:	0009a583          	lw	a1,0(s3)
800065f0:	00b50023          	sb	a1,0(a0)
800065f4:	a0b1                	j	80006640 <__SEGGER_RTL_vfprintf+0x874>
800065f6:	40a00533          	neg	a0,a0
800065fa:	dbaff0ef          	jal	80005bb4 <__SEGGER_RTL_pow10f>
800065fe:	10a4f4d3          	fmul.s	fs1,fs1,fa0
80006602:	a134a553          	feq.s	a0,fs1,fs3
80006606:	16051563          	bnez	a0,80006770 <__SEGGER_RTL_vfprintf+0x9a4>
8000660a:	20948553          	fmv.s	fa0,fs1
8000660e:	ae8ff0ef          	jal	800058f6 <__SEGGER_RTL_float32_isinf>
80006612:	12050a63          	beqz	a0,80006746 <__SEGGER_RTL_vfprintf+0x97a>
80006616:	a1349553          	flt.s	a0,fs1,fs3
8000661a:	6589                	lui	a1,0x2
8000661c:	00bb75b3          	and	a1,s6,a1
80006620:	4e050163          	beqz	a0,80006b02 <__SEGGER_RTL_vfprintf+0xd36>
80006624:	8000a537          	lui	a0,0x8000a
80006628:	e4c50513          	addi	a0,a0,-436 # 80009e4c <.L.str.2>
8000662c:	4e058b63          	beqz	a1,80006b22 <__SEGGER_RTL_vfprintf+0xd56>
80006630:	8000a537          	lui	a0,0x8000a
80006634:	e4750513          	addi	a0,a0,-441 # 80009e47 <.L.str.1>
80006638:	a1ed                	j	80006b22 <__SEGGER_RTL_vfprintf+0xd56>
8000663a:	c10c                	sw	a1,0(a0)
8000663c:	00052223          	sw	zero,4(a0)
80006640:	0491                	addi	s1,s1,4
80006642:	81bff06f          	j	80005e5c <__SEGGER_RTL_vfprintf+0x90>
80006646:	fff54593          	not	a1,a0
8000664a:	95d6                	add	a1,a1,s5
8000664c:	4641                	li	a2,16
8000664e:	8aae                	mv	s5,a1
80006650:	00c5c363          	blt	a1,a2,80006656 <__SEGGER_RTL_vfprintf+0x88a>
80006654:	4ac1                	li	s5,16
80006656:	e695                	bnez	a3,80006682 <__SEGGER_RTL_vfprintf+0x8b6>
80006658:	c58d                	beqz	a1,80006682 <__SEGGER_RTL_vfprintf+0x8b6>
8000665a:	8556                	mv	a0,s5
8000665c:	d58ff0ef          	jal	80005bb4 <__SEGGER_RTL_pow10f>
80006660:	10a4f7d3          	fmul.s	fa5,fs1,fa0
80006664:	0177f553          	fadd.s	fa0,fa5,fs7
80006668:	449020ef          	jal	800092b0 <floorf>
8000666c:	208405d3          	fmv.s	fa1,fs0
80006670:	ad0ff0ef          	jal	80005940 <fmodf>
80006674:	a1352553          	feq.s	a0,fa0,fs3
80006678:	c501                	beqz	a0,80006680 <__SEGGER_RTL_vfprintf+0x8b4>
8000667a:	1afd                	addi	s5,s5,-1
8000667c:	fc0a9fe3          	bnez	s5,8000665a <__SEGGER_RTL_vfprintf+0x88e>
80006680:	4576                	lw	a0,92(sp)
80006682:	415005b3          	neg	a1,s5
80006686:	1541                	addi	a0,a0,-16
80006688:	00a5c363          	blt	a1,a0,8000668e <__SEGGER_RTL_vfprintf+0x8c2>
8000668c:	852e                	mv	a0,a1
8000668e:	d26ff0ef          	jal	80005bb4 <__SEGGER_RTL_pow10f>
80006692:	557d                	li	a0,-1
80006694:	3d1020ef          	jal	80009264 <ldexpf>
80006698:	4576                	lw	a0,92(sp)
8000669a:	00a4f4d3          	fadd.s	fs1,fs1,fa0
8000669e:	0505                	addi	a0,a0,1
800066a0:	d14ff0ef          	jal	80005bb4 <__SEGGER_RTL_pow10f>
800066a4:	4576                	lw	a0,92(sp)
800066a6:	a09505d3          	fle.s	a1,fa0,fs1
800066aa:	8c5e                	mv	s8,s7
800066ac:	952e                	add	a0,a0,a1
800066ae:	02054563          	bltz	a0,800066d8 <__SEGGER_RTL_vfprintf+0x90c>
800066b2:	45c5                	li	a1,17
800066b4:	02b56663          	bltu	a0,a1,800066e0 <__SEGGER_RTL_vfprintf+0x914>
800066b8:	ff050593          	addi	a1,a0,-16
800066bc:	ceae                	sw	a1,92(sp)
800066be:	40ad0533          	sub	a0,s10,a0
800066c2:	cf2ff0ef          	jal	80005bb4 <__SEGGER_RTL_pow10f>
800066c6:	10a4f553          	fmul.s	fa0,fs1,fa0
800066ca:	2ad020ef          	jal	80009176 <__fixunssfdi>
800066ce:	842a                	mv	s0,a0
800066d0:	84ae                	mv	s1,a1
800066d2:	213984d3          	fmv.s	fs1,fs3
800066d6:	a005                	j	800066f6 <__SEGGER_RTL_vfprintf+0x92a>
800066d8:	4401                	li	s0,0
800066da:	4481                	li	s1,0
800066dc:	ce82                	sw	zero,92(sp)
800066de:	a821                	j	800066f6 <__SEGGER_RTL_vfprintf+0x92a>
800066e0:	ce82                	sw	zero,92(sp)
800066e2:	20948553          	fmv.s	fa0,fs1
800066e6:	291020ef          	jal	80009176 <__fixunssfdi>
800066ea:	842a                	mv	s0,a0
800066ec:	84ae                	mv	s1,a1
800066ee:	868ff0ef          	jal	80005756 <__floatundisf>
800066f2:	08a4f4d3          	fsub.s	fs1,fs1,fa0
800066f6:	4b81                	li	s7,0
800066f8:	bffb7a13          	andi	s4,s6,-1025
800066fc:	418a8533          	sub	a0,s5,s8
80006700:	800035b7          	lui	a1,0x80003
80006704:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
80006708:	05a1                	addi	a1,a1,8
8000670a:	56a2                	lw	a3,40(sp)
8000670c:	41d0                	lw	a2,4(a1)
8000670e:	00c48563          	beq	s1,a2,80006718 <__SEGGER_RTL_vfprintf+0x94c>
80006712:	00c4b633          	sltu	a2,s1,a2
80006716:	a021                	j	8000671e <__SEGGER_RTL_vfprintf+0x952>
80006718:	4190                	lw	a2,0(a1)
8000671a:	00c43633          	sltu	a2,s0,a2
8000671e:	0505                	addi	a0,a0,1
80006720:	0b85                	addi	s7,s7,1
80006722:	05a1                	addi	a1,a1,8
80006724:	d665                	beqz	a2,8000670c <__SEGGER_RTL_vfprintf+0x940>
80006726:	45f6                	lw	a1,92(sp)
80006728:	00dae633          	or	a2,s5,a3
8000672c:	060b7693          	andi	a3,s6,96
80006730:	00163613          	seqz	a2,a2
80006734:	00d036b3          	snez	a3,a3
80006738:	fff6c693          	not	a3,a3
8000673c:	9636                	add	a2,a2,a3
8000673e:	8e0d                	sub	a2,a2,a1
80006740:	40a60c33          	sub	s8,a2,a0
80006744:	aa95                	j	800068b8 <__SEGGER_RTL_vfprintf+0xaec>
80006746:	4576                	lw	a0,92(sp)
80006748:	a09405d3          	fle.s	a1,fs0,fs1
8000674c:	c981                	beqz	a1,8000675c <__SEGGER_RTL_vfprintf+0x990>
8000674e:	1884f4d3          	fdiv.s	fs1,fs1,fs0
80006752:	a09405d3          	fle.s	a1,fs0,fs1
80006756:	0505                	addi	a0,a0,1
80006758:	f9fd                	bnez	a1,8000674e <__SEGGER_RTL_vfprintf+0x982>
8000675a:	ceaa                	sw	a0,92(sp)
8000675c:	a15495d3          	flt.s	a1,fs1,fs5
80006760:	c981                	beqz	a1,80006770 <__SEGGER_RTL_vfprintf+0x9a4>
80006762:	1084f4d3          	fmul.s	fs1,fs1,fs0
80006766:	a15495d3          	flt.s	a1,fs1,fs5
8000676a:	157d                	addi	a0,a0,-1
8000676c:	f9fd                	bnez	a1,80006762 <__SEGGER_RTL_vfprintf+0x996>
8000676e:	ceaa                	sw	a0,92(sp)
80006770:	001ab513          	seqz	a0,s5
80006774:	5582                	lw	a1,32(sp)
80006776:	8da1                	xor	a1,a1,s0
80006778:	0015b593          	seqz	a1,a1
8000677c:	40ba8ab3          	sub	s5,s5,a1
80006780:	157d                	addi	a0,a0,-1
80006782:	01557a33          	and	s4,a0,s5
80006786:	41400533          	neg	a0,s4
8000678a:	c2aff0ef          	jal	80005bb4 <__SEGGER_RTL_pow10f>
8000678e:	557d                	li	a0,-1
80006790:	2d5020ef          	jal	80009264 <ldexpf>
80006794:	00a4f4d3          	fadd.s	fs1,fs1,fa0
80006798:	a0940553          	fle.s	a0,fs0,fs1
8000679c:	c511                	beqz	a0,800067a8 <__SEGGER_RTL_vfprintf+0x9dc>
8000679e:	4576                	lw	a0,92(sp)
800067a0:	0505                	addi	a0,a0,1
800067a2:	ceaa                	sw	a0,92(sp)
800067a4:	1884f4d3          	fdiv.s	fs1,fs1,fs0
800067a8:	060a0363          	beqz	s4,8000680e <__SEGGER_RTL_vfprintf+0xa42>
800067ac:	5502                	lw	a0,32(sp)
800067ae:	c8050513          	addi	a0,a0,-896
800067b2:	00ab7533          	and	a0,s6,a0
800067b6:	45b2                	lw	a1,12(sp)
800067b8:	04b51c63          	bne	a0,a1,80006810 <__SEGGER_RTL_vfprintf+0xa44>
800067bc:	4541                	li	a0,16
800067be:	00aa4363          	blt	s4,a0,800067c4 <__SEGGER_RTL_vfprintf+0x9f8>
800067c2:	4a41                	li	s4,16
800067c4:	8552                	mv	a0,s4
800067c6:	beeff0ef          	jal	80005bb4 <__SEGGER_RTL_pow10f>
800067ca:	10a4f553          	fmul.s	fa0,fs1,fa0
800067ce:	1a9020ef          	jal	80009176 <__fixunssfdi>
800067d2:	84aa                	mv	s1,a0
800067d4:	8d4d                	or	a0,a0,a1
800067d6:	cd05                	beqz	a0,8000680e <__SEGGER_RTL_vfprintf+0xa42>
800067d8:	842e                	mv	s0,a1
800067da:	4629                	li	a2,10
800067dc:	8526                	mv	a0,s1
800067de:	85a2                	mv	a1,s0
800067e0:	4681                	li	a3,0
800067e2:	347020ef          	jal	80009328 <__udivdi3>
800067e6:	03258633          	mul	a2,a1,s2
800067ea:	032536b3          	mulhu	a3,a0,s2
800067ee:	9636                	add	a2,a2,a3
800067f0:	032506b3          	mul	a3,a0,s2
800067f4:	8c11                	sub	s0,s0,a2
800067f6:	00d4b633          	sltu	a2,s1,a3
800067fa:	8c11                	sub	s0,s0,a2
800067fc:	8c95                	sub	s1,s1,a3
800067fe:	8c45                	or	s0,s0,s1
80006800:	32041463          	bnez	s0,80006b28 <__SEGGER_RTL_vfprintf+0xd5c>
80006804:	1a7d                	addi	s4,s4,-1
80006806:	84aa                	mv	s1,a0
80006808:	842e                	mv	s0,a1
8000680a:	fc0a18e3          	bnez	s4,800067da <__SEGGER_RTL_vfprintf+0xa0e>
8000680e:	4a81                	li	s5,0
80006810:	080b7593          	andi	a1,s6,128
80006814:	415b8633          	sub	a2,s7,s5
80006818:	4576                	lw	a0,92(sp)
8000681a:	00bae5b3          	or	a1,s5,a1
8000681e:	00b035b3          	snez	a1,a1
80006822:	40b605b3          	sub	a1,a2,a1
80006826:	013b1613          	slli	a2,s6,0x13
8000682a:	15ed                	addi	a1,a1,-5
8000682c:	00064463          	bltz	a2,80006834 <__SEGGER_RTL_vfprintf+0xa68>
80006830:	4b85                	li	s7,1
80006832:	a881                	j	80006882 <__SEGGER_RTL_vfprintf+0xab6>
80006834:	4622                	lw	a2,8(sp)
80006836:	02c51633          	mulh	a2,a0,a2
8000683a:	01f65693          	srli	a3,a2,0x1f
8000683e:	9636                	add	a2,a2,a3
80006840:	00161693          	slli	a3,a2,0x1
80006844:	40c50633          	sub	a2,a0,a2
80006848:	8e15                	sub	a2,a2,a3
8000684a:	0609                	addi	a2,a2,2
8000684c:	060a                	slli	a2,a2,0x2
8000684e:	bb818693          	addi	a3,gp,-1096 # 80003450 <.LJTI0_3>
80006852:	9636                	add	a2,a2,a3
80006854:	4218                	lw	a4,0(a2)
80006856:	4609                	li	a2,2
80006858:	56fd                	li	a3,-1
8000685a:	4b85                	li	s7,1
8000685c:	208407d3          	fmv.s	fa5,fs0
80006860:	8702                	jr	a4
80006862:	460d                	li	a2,3
80006864:	56f9                	li	a3,-2
80006866:	216b07d3          	fmv.s	fa5,fs6
8000686a:	10f4f4d3          	fmul.s	fs1,fs1,fa5
8000686e:	9536                	add	a0,a0,a3
80006870:	ceaa                	sw	a0,92(sp)
80006872:	95b6                	add	a1,a1,a3
80006874:	8bb2                	mv	s7,a2
80006876:	01502633          	sgtz	a2,s5
8000687a:	40c00633          	neg	a2,a2
8000687e:	01567ab3          	and	s5,a2,s5
80006882:	4652                	lw	a2,20(sp)
80006884:	00cb7a33          	and	s4,s6,a2
80006888:	060b7613          	andi	a2,s6,96
8000688c:	00c03633          	snez	a2,a2
80006890:	40c58433          	sub	s0,a1,a2
80006894:	9f2ff0ef          	jal	80005a86 <abs>
80006898:	06452513          	slti	a0,a0,100
8000689c:	00154513          	xori	a0,a0,1
800068a0:	40a40c33          	sub	s8,s0,a0
800068a4:	20948553          	fmv.s	fa0,fs1
800068a8:	0cf020ef          	jal	80009176 <__fixunssfdi>
800068ac:	842a                	mv	s0,a0
800068ae:	84ae                	mv	s1,a1
800068b0:	ea7fe0ef          	jal	80005756 <__floatundisf>
800068b4:	08a4f4d3          	fsub.s	fs1,fs1,fa0
800068b8:	01802533          	sgtz	a0,s8
800068bc:	40a00533          	neg	a0,a0
800068c0:	210a7593          	andi	a1,s4,528
800068c4:	01857b33          	and	s6,a0,s8
800068c8:	e999                	bnez	a1,800068de <__SEGGER_RTL_vfprintf+0xb12>
800068ca:	01805a63          	blez	s8,800068de <__SEGGER_RTL_vfprintf+0xb12>
800068ce:	1b7d                	addi	s6,s6,-1
800068d0:	02000593          	li	a1,32
800068d4:	854e                	mv	a0,s3
800068d6:	b1cff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
800068da:	fe0b1ae3          	bnez	s6,800068ce <__SEGGER_RTL_vfprintf+0xb02>
800068de:	05e00c13          	li	s8,94
800068e2:	020a7593          	andi	a1,s4,32
800068e6:	040a7513          	andi	a0,s4,64
800068ea:	e589                	bnez	a1,800068f4 <__SEGGER_RTL_vfprintf+0xb28>
800068ec:	cd09                	beqz	a0,80006906 <__SEGGER_RTL_vfprintf+0xb3a>
800068ee:	02000593          	li	a1,32
800068f2:	a039                	j	80006900 <__SEGGER_RTL_vfprintf+0xb34>
800068f4:	c501                	beqz	a0,800068fc <__SEGGER_RTL_vfprintf+0xb30>
800068f6:	02d00593          	li	a1,45
800068fa:	a019                	j	80006900 <__SEGGER_RTL_vfprintf+0xb34>
800068fc:	02b00593          	li	a1,43
80006900:	854e                	mv	a0,s3
80006902:	af0ff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006906:	010a7513          	andi	a0,s4,16
8000690a:	e919                	bnez	a0,80006920 <__SEGGER_RTL_vfprintf+0xb54>
8000690c:	000b0a63          	beqz	s6,80006920 <__SEGGER_RTL_vfprintf+0xb54>
80006910:	1b7d                	addi	s6,s6,-1
80006912:	03000593          	li	a1,48
80006916:	854e                	mv	a0,s3
80006918:	adaff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
8000691c:	fe0b1ae3          	bnez	s6,80006910 <__SEGGER_RTL_vfprintf+0xb44>
80006920:	1bfd                	addi	s7,s7,-1
80006922:	003b9513          	slli	a0,s7,0x3
80006926:	800035b7          	lui	a1,0x80003
8000692a:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
8000692e:	95aa                	add	a1,a1,a0
80006930:	41c8                	lw	a0,4(a1)
80006932:	418c                	lw	a1,0(a1)
80006934:	02a48863          	beq	s1,a0,80006964 <__SEGGER_RTL_vfprintf+0xb98>
80006938:	00a4b633          	sltu	a2,s1,a0
8000693c:	e61d                	bnez	a2,8000696a <__SEGGER_RTL_vfprintf+0xb9e>
8000693e:	03000613          	li	a2,48
80006942:	00b436b3          	sltu	a3,s0,a1
80006946:	8c89                	sub	s1,s1,a0
80006948:	8c95                	sub	s1,s1,a3
8000694a:	8c0d                	sub	s0,s0,a1
8000694c:	00a48563          	beq	s1,a0,80006956 <__SEGGER_RTL_vfprintf+0xb8a>
80006950:	00a4b6b3          	sltu	a3,s1,a0
80006954:	a019                	j	8000695a <__SEGGER_RTL_vfprintf+0xb8e>
80006956:	00b436b3          	sltu	a3,s0,a1
8000695a:	0605                	addi	a2,a2,1
8000695c:	d2fd                	beqz	a3,80006942 <__SEGGER_RTL_vfprintf+0xb76>
8000695e:	0ff67593          	zext.b	a1,a2
80006962:	a031                	j	8000696e <__SEGGER_RTL_vfprintf+0xba2>
80006964:	00b43633          	sltu	a2,s0,a1
80006968:	da79                	beqz	a2,8000693e <__SEGGER_RTL_vfprintf+0xb72>
8000696a:	03000593          	li	a1,48
8000696e:	854e                	mv	a0,s3
80006970:	a82ff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006974:	fa0b96e3          	bnez	s7,80006920 <__SEGGER_RTL_vfprintf+0xb54>
80006978:	5502                	lw	a0,32(sp)
8000697a:	c0050513          	addi	a0,a0,-1024
8000697e:	00aa7433          	and	s0,s4,a0
80006982:	cc01                	beqz	s0,8000699a <__SEGGER_RTL_vfprintf+0xbce>
80006984:	4576                	lw	a0,92(sp)
80006986:	00a05a63          	blez	a0,8000699a <__SEGGER_RTL_vfprintf+0xbce>
8000698a:	157d                	addi	a0,a0,-1
8000698c:	ceaa                	sw	a0,92(sp)
8000698e:	03000593          	li	a1,48
80006992:	854e                	mv	a0,s3
80006994:	a5eff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006998:	b7f5                	j	80006984 <__SEGGER_RTL_vfprintf+0xbb8>
8000699a:	080a7513          	andi	a0,s4,128
8000699e:	00aae533          	or	a0,s5,a0
800069a2:	54b2                	lw	s1,44(sp)
800069a4:	cd55                	beqz	a0,80006a60 <__SEGGER_RTL_vfprintf+0xc94>
800069a6:	02e00593          	li	a1,46
800069aa:	854e                	mv	a0,s3
800069ac:	a46ff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
800069b0:	45c1                	li	a1,16
800069b2:	8556                	mv	a0,s5
800069b4:	00bac363          	blt	s5,a1,800069ba <__SEGGER_RTL_vfprintf+0xbee>
800069b8:	4541                	li	a0,16
800069ba:	00a025b3          	sgtz	a1,a0
800069be:	4676                	lw	a2,92(sp)
800069c0:	40b005b3          	neg	a1,a1
800069c4:	00a5fbb3          	and	s7,a1,a0
800069c8:	00143513          	seqz	a0,s0
800069cc:	157d                	addi	a0,a0,-1
800069ce:	8d71                	and	a0,a0,a2
800069d0:	40ab8533          	sub	a0,s7,a0
800069d4:	9e0ff0ef          	jal	80005bb4 <__SEGGER_RTL_pow10f>
800069d8:	07505563          	blez	s5,80006a42 <__SEGGER_RTL_vfprintf+0xc76>
800069dc:	10a4f553          	fmul.s	fa0,fs1,fa0
800069e0:	796020ef          	jal	80009176 <__fixunssfdi>
800069e4:	842a                	mv	s0,a0
800069e6:	84ae                	mv	s1,a1
800069e8:	8c5e                	mv	s8,s7
800069ea:	1c7d                	addi	s8,s8,-1
800069ec:	003c1513          	slli	a0,s8,0x3
800069f0:	800035b7          	lui	a1,0x80003
800069f4:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
800069f8:	95aa                	add	a1,a1,a0
800069fa:	41c8                	lw	a0,4(a1)
800069fc:	418c                	lw	a1,0(a1)
800069fe:	02a48863          	beq	s1,a0,80006a2e <__SEGGER_RTL_vfprintf+0xc62>
80006a02:	00a4b633          	sltu	a2,s1,a0
80006a06:	e61d                	bnez	a2,80006a34 <__SEGGER_RTL_vfprintf+0xc68>
80006a08:	03000613          	li	a2,48
80006a0c:	00b436b3          	sltu	a3,s0,a1
80006a10:	8c89                	sub	s1,s1,a0
80006a12:	8c95                	sub	s1,s1,a3
80006a14:	8c0d                	sub	s0,s0,a1
80006a16:	00a48563          	beq	s1,a0,80006a20 <__SEGGER_RTL_vfprintf+0xc54>
80006a1a:	00a4b6b3          	sltu	a3,s1,a0
80006a1e:	a019                	j	80006a24 <__SEGGER_RTL_vfprintf+0xc58>
80006a20:	00b436b3          	sltu	a3,s0,a1
80006a24:	0605                	addi	a2,a2,1
80006a26:	d2fd                	beqz	a3,80006a0c <__SEGGER_RTL_vfprintf+0xc40>
80006a28:	0ff67593          	zext.b	a1,a2
80006a2c:	a031                	j	80006a38 <__SEGGER_RTL_vfprintf+0xc6c>
80006a2e:	00b43633          	sltu	a2,s0,a1
80006a32:	da79                	beqz	a2,80006a08 <__SEGGER_RTL_vfprintf+0xc3c>
80006a34:	03000593          	li	a1,48
80006a38:	854e                	mv	a0,s3
80006a3a:	9b8ff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006a3e:	fa0c16e3          	bnez	s8,800069ea <__SEGGER_RTL_vfprintf+0xc1e>
80006a42:	417a8533          	sub	a0,s5,s7
80006a46:	05e00c13          	li	s8,94
80006a4a:	54b2                	lw	s1,44(sp)
80006a4c:	c911                	beqz	a0,80006a60 <__SEGGER_RTL_vfprintf+0xc94>
80006a4e:	415b8433          	sub	s0,s7,s5
80006a52:	03000593          	li	a1,48
80006a56:	854e                	mv	a0,s3
80006a58:	99aff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006a5c:	0405                	addi	s0,s0,1
80006a5e:	f875                	bnez	s0,80006a52 <__SEGGER_RTL_vfprintf+0xc86>
80006a60:	400a7513          	andi	a0,s4,1024
80006a64:	c579                	beqz	a0,80006b32 <__SEGGER_RTL_vfprintf+0xd66>
80006a66:	0a4a                	slli	s4,s4,0x12
80006a68:	41fa5513          	srai	a0,s4,0x1f
80006a6c:	9901                	andi	a0,a0,-32
80006a6e:	06550593          	addi	a1,a0,101
80006a72:	854e                	mv	a0,s3
80006a74:	97eff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006a78:	4576                	lw	a0,92(sp)
80006a7a:	00054963          	bltz	a0,80006a8c <__SEGGER_RTL_vfprintf+0xcc0>
80006a7e:	02b00593          	li	a1,43
80006a82:	854e                	mv	a0,s3
80006a84:	96eff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006a88:	4576                	lw	a0,92(sp)
80006a8a:	a811                	j	80006a9e <__SEGGER_RTL_vfprintf+0xcd2>
80006a8c:	02d00593          	li	a1,45
80006a90:	854e                	mv	a0,s3
80006a92:	960ff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006a96:	4576                	lw	a0,92(sp)
80006a98:	40a00533          	neg	a0,a0
80006a9c:	ceaa                	sw	a0,92(sp)
80006a9e:	06400493          	li	s1,100
80006aa2:	02954663          	blt	a0,s1,80006ace <__SEGGER_RTL_vfprintf+0xd02>
80006aa6:	4442                	lw	s0,16(sp)
80006aa8:	02853533          	mulhu	a0,a0,s0
80006aac:	8115                	srli	a0,a0,0x5
80006aae:	03050593          	addi	a1,a0,48
80006ab2:	854e                	mv	a0,s3
80006ab4:	93eff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006ab8:	4576                	lw	a0,92(sp)
80006aba:	028515b3          	mulh	a1,a0,s0
80006abe:	01f5d613          	srli	a2,a1,0x1f
80006ac2:	8595                	srai	a1,a1,0x5
80006ac4:	95b2                	add	a1,a1,a2
80006ac6:	029585b3          	mul	a1,a1,s1
80006aca:	8d0d                	sub	a0,a0,a1
80006acc:	ceaa                	sw	a0,92(sp)
80006ace:	54b2                	lw	s1,44(sp)
80006ad0:	4462                	lw	s0,24(sp)
80006ad2:	02851533          	mulh	a0,a0,s0
80006ad6:	01f55593          	srli	a1,a0,0x1f
80006ada:	8509                	srai	a0,a0,0x2
80006adc:	952e                	add	a0,a0,a1
80006ade:	03050593          	addi	a1,a0,48
80006ae2:	854e                	mv	a0,s3
80006ae4:	90eff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006ae8:	4576                	lw	a0,92(sp)
80006aea:	028515b3          	mulh	a1,a0,s0
80006aee:	01f5d613          	srli	a2,a1,0x1f
80006af2:	8589                	srai	a1,a1,0x2
80006af4:	95b2                	add	a1,a1,a2
80006af6:	032585b3          	mul	a1,a1,s2
80006afa:	8d0d                	sub	a0,a0,a1
80006afc:	03050593          	addi	a1,a0,48
80006b00:	a035                	j	80006b2c <__SEGGER_RTL_vfprintf+0xd60>
80006b02:	c591                	beqz	a1,80006b0e <__SEGGER_RTL_vfprintf+0xd42>
80006b04:	8000a5b7          	lui	a1,0x8000a
80006b08:	e5158593          	addi	a1,a1,-431 # 80009e51 <.L.str.3>
80006b0c:	a029                	j	80006b16 <__SEGGER_RTL_vfprintf+0xd4a>
80006b0e:	8000a5b7          	lui	a1,0x8000a
80006b12:	e5658593          	addi	a1,a1,-426 # 80009e56 <.L.str.4>
80006b16:	00158513          	addi	a0,a1,1
80006b1a:	020b7613          	andi	a2,s6,32
80006b1e:	c211                	beqz	a2,80006b22 <__SEGGER_RTL_vfprintf+0xd56>
80006b20:	852e                	mv	a0,a1
80006b22:	effb7b13          	andi	s6,s6,-257
80006b26:	b8f1                	j	80006402 <__SEGGER_RTL_vfprintf+0x636>
80006b28:	8ad2                	mv	s5,s4
80006b2a:	b1dd                	j	80006810 <__SEGGER_RTL_vfprintf+0xa44>
80006b2c:	854e                	mv	a0,s3
80006b2e:	8c4ff0ef          	jal	80005bf2 <__SEGGER_RTL_putc>
80006b32:	b20b0563          	beqz	s6,80005e5c <__SEGGER_RTL_vfprintf+0x90>
80006b36:	1b7d                	addi	s6,s6,-1
80006b38:	02000593          	li	a1,32
80006b3c:	bfc5                	j	80006b2c <__SEGGER_RTL_vfprintf+0xd60>
80006b3e:	00c9a503          	lw	a0,12(s3)
80006b42:	c911                	beqz	a0,80006b56 <__SEGGER_RTL_vfprintf+0xd8a>
80006b44:	0009a583          	lw	a1,0(s3)
80006b48:	0049a603          	lw	a2,4(s3)
80006b4c:	00c5f563          	bgeu	a1,a2,80006b56 <__SEGGER_RTL_vfprintf+0xd8a>
80006b50:	952e                	add	a0,a0,a1
80006b52:	00050023          	sb	zero,0(a0)
80006b56:	854e                	mv	a0,s3
80006b58:	93aff0ef          	jal	80005c92 <__SEGGER_RTL_prin_flush>
80006b5c:	0009a503          	lw	a0,0(s3)
80006b60:	7476                	flw	fs0,124(sp)
80006b62:	74e6                	flw	fs1,120(sp)
80006b64:	7956                	flw	fs2,116(sp)
80006b66:	79c6                	flw	fs3,112(sp)
80006b68:	7a36                	flw	fs4,108(sp)
80006b6a:	7aa6                	flw	fs5,104(sp)
80006b6c:	7b16                	flw	fs6,100(sp)
80006b6e:	7b86                	flw	fs7,96(sp)
80006b70:	6109                	addi	sp,sp,128
80006b72:	4e80206f          	j	8000905a <__riscv_restore_12>
80006b76:	854e                	mv	a0,s3
80006b78:	91aff0ef          	jal	80005c92 <__SEGGER_RTL_prin_flush>
80006b7c:	557d                	li	a0,-1
80006b7e:	b7cd                	j	80006b60 <__SEGGER_RTL_vfprintf+0xd94>

Disassembly of section .segger.init.__SEGGER_init_heap:

80006b80 <__SEGGER_init_heap>:
80006b80:	00200537          	lui	a0,0x200
80006b84:	24850513          	addi	a0,a0,584 # 200248 <__heap_start__>

80006b88 <.Lpcrel_hi1>:
80006b88:	002045b7          	lui	a1,0x204
80006b8c:	24858593          	addi	a1,a1,584 # 204248 <__heap_end__>
80006b90:	8d89                	sub	a1,a1,a0
80006b92:	a009                	j	80006b94 <__SEGGER_RTL_init_heap>

Disassembly of section .text.libc.__SEGGER_RTL_init_heap:

80006b94 <__SEGGER_RTL_init_heap>:
80006b94:	4621                	li	a2,8
80006b96:	00c5e963          	bltu	a1,a2,80006ba8 <__SEGGER_RTL_init_heap+0x14>
80006b9a:	01200637          	lui	a2,0x1200
80006b9e:	02a62a23          	sw	a0,52(a2) # 1200034 <__SEGGER_RTL_heap_globals.0>
80006ba2:	00052023          	sw	zero,0(a0)
80006ba6:	c14c                	sw	a1,4(a0)
80006ba8:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_toupper:

80006baa <__SEGGER_RTL_ascii_toupper>:
80006baa:	f9f50593          	addi	a1,a0,-97
80006bae:	01a5b593          	sltiu	a1,a1,26
80006bb2:	40b005b3          	neg	a1,a1
80006bb6:	9981                	andi	a1,a1,-32
80006bb8:	952e                	add	a0,a0,a1
80006bba:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_tolower:

80006bbc <__SEGGER_RTL_ascii_tolower>:
80006bbc:	fbf50593          	addi	a1,a0,-65
80006bc0:	01a5b593          	sltiu	a1,a1,26
80006bc4:	0596                	slli	a1,a1,0x5
80006bc6:	8d4d                	or	a0,a0,a1
80006bc8:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_towupper:

80006bca <__SEGGER_RTL_ascii_towupper>:
80006bca:	f9f50593          	addi	a1,a0,-97
80006bce:	01a5b593          	sltiu	a1,a1,26
80006bd2:	40b005b3          	neg	a1,a1
80006bd6:	9981                	andi	a1,a1,-32
80006bd8:	952e                	add	a0,a0,a1
80006bda:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_towlower:

80006bdc <__SEGGER_RTL_ascii_towlower>:
80006bdc:	fbf50593          	addi	a1,a0,-65
80006be0:	01a5b593          	sltiu	a1,a1,26
80006be4:	0596                	slli	a1,a1,0x5
80006be6:	8d4d                	or	a0,a0,a1
80006be8:	8082                	ret

Disassembly of section .text.pwmv2_get_default_config:

80006bea <pwmv2_get_default_config>:
{
80006bea:	7179                	addi	sp,sp,-48
80006bec:	c62a                	sw	a0,12(sp)
    *config = (pwmv2_config_t){0};
80006bee:	47b2                	lw	a5,12(sp)
80006bf0:	0007a023          	sw	zero,0(a5)
80006bf4:	0007a223          	sw	zero,4(a5)
80006bf8:	0007a423          	sw	zero,8(a5)
80006bfc:	0007a623          	sw	zero,12(a5)
80006c00:	0007a823          	sw	zero,16(a5)
80006c04:	0007aa23          	sw	zero,20(a5)
80006c08:	0007ac23          	sw	zero,24(a5)
}
80006c0c:	0001                	nop
80006c0e:	6145                	addi	sp,sp,48
80006c10:	8082                	ret

Disassembly of section .text.pwmv2_issue_shadow_register_lock_event:

80006c12 <pwmv2_issue_shadow_register_lock_event>:
{
80006c12:	1141                	addi	sp,sp,-16
80006c14:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
80006c16:	47b2                	lw	a5,12(sp)
80006c18:	5ff8                	lw	a4,124(a5)
80006c1a:	800007b7          	lui	a5,0x80000
80006c1e:	8f5d                	or	a4,a4,a5
80006c20:	47b2                	lw	a5,12(sp)
80006c22:	dff8                	sw	a4,124(a5)
}
80006c24:	0001                	nop
80006c26:	0141                	addi	sp,sp,16
80006c28:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_lock:

80006c2a <pwmv2_shadow_register_lock>:
{
80006c2a:	1141                	addi	sp,sp,-16
80006c2c:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
80006c2e:	47b2                	lw	a5,12(sp)
80006c30:	5ff8                	lw	a4,124(a5)
80006c32:	800007b7          	lui	a5,0x80000
80006c36:	8f5d                	or	a4,a4,a5
80006c38:	47b2                	lw	a5,12(sp)
80006c3a:	dff8                	sw	a4,124(a5)
}
80006c3c:	0001                	nop
80006c3e:	0141                	addi	sp,sp,16
80006c40:	8082                	ret

Disassembly of section .text.pwmv2_enable_multi_counter_sync:

80006c42 <pwmv2_enable_multi_counter_sync>:
{
80006c42:	1141                	addi	sp,sp,-16
80006c44:	c62a                	sw	a0,12(sp)
80006c46:	87ae                	mv	a5,a1
80006c48:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG &= ~(PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET(mask));
80006c4c:	47b2                	lw	a5,12(sp)
80006c4e:	5407a703          	lw	a4,1344(a5) # 80000540 <__NOR_CFG_OPTION_segment_used_end__+0x130>
80006c52:	00b14783          	lbu	a5,11(sp)
80006c56:	8bbd                	andi	a5,a5,15
80006c58:	fff7c793          	not	a5,a5
80006c5c:	8f7d                	and	a4,a4,a5
80006c5e:	47b2                	lw	a5,12(sp)
80006c60:	54e7a023          	sw	a4,1344(a5)
    fencerw();
80006c64:	0330000f          	fence	rw,rw
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET(mask);
80006c68:	47b2                	lw	a5,12(sp)
80006c6a:	5407a703          	lw	a4,1344(a5)
80006c6e:	00b14783          	lbu	a5,11(sp)
80006c72:	8bbd                	andi	a5,a5,15
80006c74:	8f5d                	or	a4,a4,a5
80006c76:	47b2                	lw	a5,12(sp)
80006c78:	54e7a023          	sw	a4,1344(a5)
}
80006c7c:	0001                	nop
80006c7e:	0141                	addi	sp,sp,16
80006c80:	8082                	ret

Disassembly of section .text.pwmv2_start_pwm_output_sync:

80006c82 <pwmv2_start_pwm_output_sync>:
{
80006c82:	1141                	addi	sp,sp,-16
80006c84:	c62a                	sw	a0,12(sp)
80006c86:	87ae                	mv	a5,a1
80006c88:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_CNT_SW_START_SET(mask);
80006c8c:	47b2                	lw	a5,12(sp)
80006c8e:	5407a703          	lw	a4,1344(a5)
80006c92:	00b14783          	lbu	a5,11(sp)
80006c96:	01079693          	slli	a3,a5,0x10
80006c9a:	000f07b7          	lui	a5,0xf0
80006c9e:	8ff5                	and	a5,a5,a3
80006ca0:	8f5d                	or	a4,a4,a5
80006ca2:	47b2                	lw	a5,12(sp)
80006ca4:	54e7a023          	sw	a4,1344(a5) # f0540 <__AXI_SRAM_segment_size__+0x70540>
}
80006ca8:	0001                	nop
80006caa:	0141                	addi	sp,sp,16
80006cac:	8082                	ret

Disassembly of section .text.pwmv2_set_shadow_val:

80006cae <pwmv2_set_shadow_val>:
{
80006cae:	1141                	addi	sp,sp,-16
80006cb0:	c62a                	sw	a0,12(sp)
80006cb2:	87ae                	mv	a5,a1
80006cb4:	c232                	sw	a2,4(sp)
80006cb6:	00f105a3          	sb	a5,11(sp)
80006cba:	87b6                	mv	a5,a3
80006cbc:	00f10523          	sb	a5,10(sp)
80006cc0:	87ba                	mv	a5,a4
80006cc2:	00f104a3          	sb	a5,9(sp)
    pwm_x->SHADOW_VAL[index] = PWMV2_SHADOW_VAL_VALUE_SET(((value << 8) | (enable_half_cycle << 7) | (high_resolution_tick)));
80006cc6:	4792                	lw	a5,4(sp)
80006cc8:	00879713          	slli	a4,a5,0x8
80006ccc:	00914783          	lbu	a5,9(sp)
80006cd0:	079e                	slli	a5,a5,0x7
80006cd2:	00f766b3          	or	a3,a4,a5
80006cd6:	00a14703          	lbu	a4,10(sp)
80006cda:	00b14783          	lbu	a5,11(sp)
80006cde:	8f55                	or	a4,a4,a3
80006ce0:	46b2                	lw	a3,12(sp)
80006ce2:	078a                	slli	a5,a5,0x2
80006ce4:	97b6                	add	a5,a5,a3
80006ce6:	c798                	sw	a4,8(a5)
}
80006ce8:	0001                	nop
80006cea:	0141                	addi	sp,sp,16
80006cec:	8082                	ret

Disassembly of section .text.pwmv2_set_reload_update_time:

80006cee <pwmv2_set_reload_update_time>:
{
80006cee:	1141                	addi	sp,sp,-16
80006cf0:	c62a                	sw	a0,12(sp)
80006cf2:	87ae                	mv	a5,a1
80006cf4:	8732                	mv	a4,a2
80006cf6:	00f105a3          	sb	a5,11(sp)
80006cfa:	87ba                	mv	a5,a4
80006cfc:	00f10523          	sb	a5,10(sp)
    pwm_x->CNT[counter].CFG0 = (pwm_x->CNT[counter].CFG0 & ~(PWMV2_CNT_CFG0_RLD_UPDATE_TIME_MASK)) | PWMV2_CNT_CFG0_RLD_UPDATE_TIME_SET(update);
80006d00:	00b14783          	lbu	a5,11(sp)
80006d04:	4732                	lw	a4,12(sp)
80006d06:	05078793          	addi	a5,a5,80
80006d0a:	0792                	slli	a5,a5,0x4
80006d0c:	97ba                	add	a5,a5,a4
80006d0e:	439c                	lw	a5,0(a5)
80006d10:	cff7f693          	andi	a3,a5,-769
80006d14:	00a14783          	lbu	a5,10(sp)
80006d18:	07a2                	slli	a5,a5,0x8
80006d1a:	3007f713          	andi	a4,a5,768
80006d1e:	00b14783          	lbu	a5,11(sp)
80006d22:	8f55                	or	a4,a4,a3
80006d24:	46b2                	lw	a3,12(sp)
80006d26:	05078793          	addi	a5,a5,80
80006d2a:	0792                	slli	a5,a5,0x4
80006d2c:	97b6                	add	a5,a5,a3
80006d2e:	c398                	sw	a4,0(a5)
}
80006d30:	0001                	nop
80006d32:	0141                	addi	sp,sp,16
80006d34:	8082                	ret

Disassembly of section .text.pwmv2_reset_counter:

80006d36 <pwmv2_reset_counter>:
{
80006d36:	1141                	addi	sp,sp,-16
80006d38:	c62a                	sw	a0,12(sp)
80006d3a:	87ae                	mv	a5,a1
80006d3c:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_RESET_SET((1 << counter));
80006d40:	47b2                	lw	a5,12(sp)
80006d42:	5407a703          	lw	a4,1344(a5)
80006d46:	00b14783          	lbu	a5,11(sp)
80006d4a:	4685                	li	a3,1
80006d4c:	00f697b3          	sll	a5,a3,a5
80006d50:	00879693          	slli	a3,a5,0x8
80006d54:	6785                	lui	a5,0x1
80006d56:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
80006d5a:	8ff5                	and	a5,a5,a3
80006d5c:	8f5d                	or	a4,a4,a5
80006d5e:	47b2                	lw	a5,12(sp)
80006d60:	54e7a023          	sw	a4,1344(a5)
}
80006d64:	0001                	nop
80006d66:	0141                	addi	sp,sp,16
80006d68:	8082                	ret

Disassembly of section .text.hpm_adc_init_default_config:

80006d6a <hpm_adc_init_default_config>:
 *
 * @param[out] config A pointer to the configuration struct of "adc_config_t".
 *
 */
static inline void hpm_adc_init_default_config(adc_config_t *config)
{
80006d6a:	1101                	addi	sp,sp,-32
80006d6c:	ce06                	sw	ra,28(sp)
80006d6e:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80006d70:	47b2                	lw	a5,12(sp)
80006d72:	0007c703          	lbu	a4,0(a5)
80006d76:	4785                	li	a5,1
80006d78:	00f70d63          	beq	a4,a5,80006d92 <.L25>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        adc12_get_default_config(&config->config.adc12);
#endif
    } else if (config->module == adc_module_adc16) {
80006d7c:	47b2                	lw	a5,12(sp)
80006d7e:	0007c703          	lbu	a4,0(a5)
80006d82:	4789                	li	a5,2
80006d84:	00f71763          	bne	a4,a5,80006d92 <.L25>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        adc16_get_default_config(&config->config.adc16);
80006d88:	47b2                	lw	a5,12(sp)
80006d8a:	07a1                	addi	a5,a5,8
80006d8c:	853e                	mv	a0,a5
80006d8e:	d76fe0ef          	jal	80005304 <adc16_get_default_config>

80006d92 <.L25>:
#endif
    }
}
80006d92:	0001                	nop
80006d94:	40f2                	lw	ra,28(sp)
80006d96:	6105                	addi	sp,sp,32
80006d98:	8082                	ret

Disassembly of section .text.hpm_adc_init_channel_default_config:

80006d9a <hpm_adc_init_channel_default_config>:
 *
 * @param[out] config A pointer to the configuration struct of "adc_channel_config_t".
 *
 */
static inline void hpm_adc_init_channel_default_config(adc_channel_config_t *config)
{
80006d9a:	1101                	addi	sp,sp,-32
80006d9c:	ce06                	sw	ra,28(sp)
80006d9e:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80006da0:	47b2                	lw	a5,12(sp)
80006da2:	0007c703          	lbu	a4,0(a5)
80006da6:	4785                	li	a5,1
80006da8:	00f70d63          	beq	a4,a5,80006dc2 <.L28>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        adc12_get_channel_default_config(&config->config.adc12_ch);
#endif
    } else if (config->module == adc_module_adc16) {
80006dac:	47b2                	lw	a5,12(sp)
80006dae:	0007c703          	lbu	a4,0(a5)
80006db2:	4789                	li	a5,2
80006db4:	00f71763          	bne	a4,a5,80006dc2 <.L28>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        adc16_get_channel_default_config(&config->config.adc16_ch);
80006db8:	47b2                	lw	a5,12(sp)
80006dba:	07a1                	addi	a5,a5,8
80006dbc:	853e                	mv	a0,a5
80006dbe:	141010ef          	jal	800086fe <adc16_get_channel_default_config>

80006dc2 <.L28>:
#endif
    }
}
80006dc2:	0001                	nop
80006dc4:	40f2                	lw	ra,28(sp)
80006dc6:	6105                	addi	sp,sp,32
80006dc8:	8082                	ret

Disassembly of section .text.hpm_adc_init:

80006dca <hpm_adc_init>:
 * @param[in] config A pointer to the configuration struct of "adc_config_t".
 * @retval status_success Initialize an ADC instance successfully.
 * @retval status_invalid_argument Initialize an ADC instance unsuccessfully because of passing one or more invalid arguments.
 */
static inline hpm_stat_t hpm_adc_init(adc_config_t *config)
{
80006dca:	1101                	addi	sp,sp,-32
80006dcc:	ce06                	sw	ra,28(sp)
80006dce:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80006dd0:	47b2                	lw	a5,12(sp)
80006dd2:	0007c703          	lbu	a4,0(a5)
80006dd6:	4785                	li	a5,1
80006dd8:	00f71463          	bne	a4,a5,80006de0 <.L30>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        return adc12_init(config->adc_base.adc12, &config->config.adc12);
#else
        return status_invalid_argument;
80006ddc:	4789                	li	a5,2
80006dde:	a015                	j	80006e02 <.L31>

80006de0 <.L30>:
#endif
    } else if (config->module == adc_module_adc16) {
80006de0:	47b2                	lw	a5,12(sp)
80006de2:	0007c703          	lbu	a4,0(a5)
80006de6:	4789                	li	a5,2
80006de8:	00f71c63          	bne	a4,a5,80006e00 <.L32>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        return adc16_init(config->adc_base.adc16, &config->config.adc16);
80006dec:	47b2                	lw	a5,12(sp)
80006dee:	43d8                	lw	a4,4(a5)
80006df0:	47b2                	lw	a5,12(sp)
80006df2:	07a1                	addi	a5,a5,8
80006df4:	85be                	mv	a1,a5
80006df6:	853a                	mv	a0,a4
80006df8:	47f010ef          	jal	80008a76 <adc16_init>
80006dfc:	87aa                	mv	a5,a0
80006dfe:	a011                	j	80006e02 <.L31>

80006e00 <.L32>:
#else
        return status_invalid_argument;
#endif
    } else {
        return status_invalid_argument;
80006e00:	4789                	li	a5,2

80006e02 <.L31>:
    }
}
80006e02:	853e                	mv	a0,a5
80006e04:	40f2                	lw	ra,28(sp)
80006e06:	6105                	addi	sp,sp,32
80006e08:	8082                	ret

Disassembly of section .text.hpm_adc_channel_init:

80006e0a <hpm_adc_channel_init>:
 * @param[in] config A pointer to the configuration struct of "adc_config_t".
 * @retval status_success Initialize an ADC instance successfully.
 * @retval status_invalid_argument Initialize an ADC instance unsuccessfully because of passing one or more invalid arguments.
 */
static inline hpm_stat_t hpm_adc_channel_init(adc_channel_config_t *config)
{
80006e0a:	1101                	addi	sp,sp,-32
80006e0c:	ce06                	sw	ra,28(sp)
80006e0e:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80006e10:	47b2                	lw	a5,12(sp)
80006e12:	0007c703          	lbu	a4,0(a5)
80006e16:	4785                	li	a5,1
80006e18:	00f71463          	bne	a4,a5,80006e20 <.L34>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        return adc12_init_channel(config->adc_base.adc12, &config->config.adc12_ch);
#else
        return status_invalid_argument;
80006e1c:	4789                	li	a5,2
80006e1e:	a015                	j	80006e42 <.L35>

80006e20 <.L34>:
#endif
    } else if (config->module == adc_module_adc16) {
80006e20:	47b2                	lw	a5,12(sp)
80006e22:	0007c703          	lbu	a4,0(a5)
80006e26:	4789                	li	a5,2
80006e28:	00f71c63          	bne	a4,a5,80006e40 <.L36>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        return adc16_init_channel(config->adc_base.adc16, &config->config.adc16_ch);
80006e2c:	47b2                	lw	a5,12(sp)
80006e2e:	43d8                	lw	a4,4(a5)
80006e30:	47b2                	lw	a5,12(sp)
80006e32:	07a1                	addi	a5,a5,8
80006e34:	85be                	mv	a1,a5
80006e36:	853a                	mv	a0,a4
80006e38:	585010ef          	jal	80008bbc <adc16_init_channel>
80006e3c:	87aa                	mv	a5,a0
80006e3e:	a011                	j	80006e42 <.L35>

80006e40 <.L36>:
#else
        return status_invalid_argument;
#endif
    } else {
        return status_invalid_argument;
80006e40:	4789                	li	a5,2

80006e42 <.L35>:
    }
}
80006e42:	853e                	mv	a0,a5
80006e44:	40f2                	lw	ra,28(sp)
80006e46:	6105                	addi	sp,sp,32
80006e48:	8082                	ret

Disassembly of section .text.hpm_adc_set_preempt_config:

80006e4a <hpm_adc_set_preempt_config>:
 * @param[in] config a pointer to configuration struct of "adc_pmt_config_t".
 * @retval status_success Configure the preemption mode for an ADC instance successfully.
 * @retval status_invalid_argument Configure the preemption mode for an ADC instance unsuccessfully because of passing one or more invalid arguments.
 */
static inline hpm_stat_t hpm_adc_set_preempt_config(adc_pmt_config_t *config)
{
80006e4a:	1101                	addi	sp,sp,-32
80006e4c:	ce06                	sw	ra,28(sp)
80006e4e:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80006e50:	47b2                	lw	a5,12(sp)
80006e52:	0007c703          	lbu	a4,0(a5)
80006e56:	4785                	li	a5,1
80006e58:	00f71463          	bne	a4,a5,80006e60 <.L38>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        return adc12_set_pmt_config(config->adc_base.adc12, &config->config.adc12);
#else
        return status_invalid_argument;
80006e5c:	4789                	li	a5,2
80006e5e:	a015                	j	80006e82 <.L39>

80006e60 <.L38>:
#endif
    } else if (config->module == adc_module_adc16) {
80006e60:	47b2                	lw	a5,12(sp)
80006e62:	0007c703          	lbu	a4,0(a5)
80006e66:	4789                	li	a5,2
80006e68:	00f71c63          	bne	a4,a5,80006e80 <.L40>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        return adc16_set_pmt_config(config->adc_base.adc16, &config->config.adc16);
80006e6c:	47b2                	lw	a5,12(sp)
80006e6e:	43d8                	lw	a4,4(a5)
80006e70:	47b2                	lw	a5,12(sp)
80006e72:	07a1                	addi	a5,a5,8
80006e74:	85be                	mv	a1,a5
80006e76:	853a                	mv	a0,a4
80006e78:	5f1010ef          	jal	80008c68 <adc16_set_pmt_config>
80006e7c:	87aa                	mv	a5,a0
80006e7e:	a011                	j	80006e82 <.L39>

80006e80 <.L40>:
#else
        return status_invalid_argument;
#endif
    } else {
        return status_invalid_argument;
80006e80:	4789                	li	a5,2

80006e82 <.L39>:
    }
}
80006e82:	853e                	mv	a0,a5
80006e84:	40f2                	lw	ra,28(sp)
80006e86:	6105                	addi	sp,sp,32
80006e88:	8082                	ret

Disassembly of section .text.hpm_adc_init_pmt_dma:

80006e8a <hpm_adc_init_pmt_dma>:
 *
 * @param[in] ptr An ADC peripheral base address.
 * @param[in] addr The start address of DMA write operation.
 */
static inline void hpm_adc_init_pmt_dma(adc_type *ptr, uint32_t addr)
{
80006e8a:	1101                	addi	sp,sp,-32
80006e8c:	ce06                	sw	ra,28(sp)
80006e8e:	c62a                	sw	a0,12(sp)
80006e90:	c42e                	sw	a1,8(sp)
    if (ptr->module == adc_module_adc12) {
80006e92:	47b2                	lw	a5,12(sp)
80006e94:	0007c703          	lbu	a4,0(a5)
80006e98:	4785                	li	a5,1
80006e9a:	00f70e63          	beq	a4,a5,80006eb6 <.L43>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        adc12_init_pmt_dma(ptr->adc_base.adc12, addr);
#endif
    } else if (ptr->module == adc_module_adc16) {
80006e9e:	47b2                	lw	a5,12(sp)
80006ea0:	0007c703          	lbu	a4,0(a5)
80006ea4:	4789                	li	a5,2
80006ea6:	00f71863          	bne	a4,a5,80006eb6 <.L43>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        adc16_init_pmt_dma(ptr->adc_base.adc16, addr);
80006eaa:	47b2                	lw	a5,12(sp)
80006eac:	43dc                	lw	a5,4(a5)
80006eae:	45a2                	lw	a1,8(sp)
80006eb0:	853e                	mv	a0,a5
80006eb2:	d95fc0ef          	jal	80003c46 <adc16_init_pmt_dma>

80006eb6 <.L43>:
#endif
    }
}
80006eb6:	0001                	nop
80006eb8:	40f2                	lw	ra,28(sp)
80006eba:	6105                	addi	sp,sp,32
80006ebc:	8082                	ret

Disassembly of section .text.qei_init:

80006ebe <qei_init>:
{
80006ebe:	1101                	addi	sp,sp,-32
80006ec0:	ce06                	sw	ra,28(sp)
    qeiv2_mode_config_t mode_config = {0};
80006ec2:	c002                	sw	zero,0(sp)
80006ec4:	c202                	sw	zero,4(sp)
80006ec6:	c402                	sw	zero,8(sp)
80006ec8:	c602                	sw	zero,12(sp)
    init_qei_trgm_pins();
80006eca:	4e9000ef          	jal	80007bb2 <init_qei_trgm_pins>
    qeiv2_config_filter(BLDC_MOTOR_QEI_BASE, qeiv2_filter_phase_a, false, qeiv2_filter_mode_delay, true, 100);
80006ece:	06400793          	li	a5,100
80006ed2:	4705                	li	a4,1
80006ed4:	4695                	li	a3,5
80006ed6:	4601                	li	a2,0
80006ed8:	4581                	li	a1,0
80006eda:	f0400537          	lui	a0,0xf0400
80006ede:	ea8fe0ef          	jal	80005586 <qeiv2_config_filter>
    qeiv2_config_filter(BLDC_MOTOR_QEI_BASE, qeiv2_filter_phase_b, false, qeiv2_filter_mode_delay, true, 100);
80006ee2:	06400793          	li	a5,100
80006ee6:	4705                	li	a4,1
80006ee8:	4695                	li	a3,5
80006eea:	4601                	li	a2,0
80006eec:	4585                	li	a1,1
80006eee:	f0400537          	lui	a0,0xf0400
80006ef2:	e94fe0ef          	jal	80005586 <qeiv2_config_filter>
    mode_config.work_mode = qeiv2_work_mode_abz;
80006ef6:	00010023          	sb	zero,0(sp)
    mode_config.spd_tmr_content_sel = qeiv2_spd_tmr_as_spd_tm;
80006efa:	000100a3          	sb	zero,1(sp)
    mode_config.z_count_inc_mode = qeiv2_z_count_inc_on_phase_count_max;
80006efe:	4785                	li	a5,1
80006f00:	00f10123          	sb	a5,2(sp)
    mode_config.phcnt_max = BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV;
80006f04:	6785                	lui	a5,0x1
80006f06:	fa078793          	addi	a5,a5,-96 # fa0 <__NOR_CFG_OPTION_segment_size__+0x3a0>
80006f0a:	c23e                	sw	a5,4(sp)
    mode_config.z_cali_enable = false;
80006f0c:	00010423          	sb	zero,8(sp)
    mode_config.z_cali_ignore_ab = false;
80006f10:	000104a3          	sb	zero,9(sp)
    mode_config.phcnt_idx = 0;
80006f14:	c602                	sw	zero,12(sp)
    qeiv2_config_mode(BLDC_MOTOR_QEI_BASE, &mode_config);
80006f16:	878a                	mv	a5,sp
80006f18:	85be                	mv	a1,a5
80006f1a:	f0400537          	lui	a0,0xf0400
80006f1e:	d92fe0ef          	jal	800054b0 <qeiv2_config_mode>
}
80006f22:	0001                	nop
80006f24:	40f2                	lw	ra,28(sp)
80006f26:	6105                	addi	sp,sp,32
80006f28:	8082                	ret

Disassembly of section .text.get_motor_angle:

80006f2a <get_motor_angle>:
{
80006f2a:	1101                	addi	sp,sp,-32
80006f2c:	ce06                	sw	ra,28(sp)
    float theta = 0;
80006f2e:	c602                	sw	zero,12(sp)
    hpm_mcl_abz_get_theta(BLDC_MOTOR_QEI_BASE, BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV,
80006f30:	0078                	addi	a4,sp,12
80006f32:	8cc1a787          	flw	fa5,-1844(gp) # 80003164 <.LC0>
80006f36:	863a                	mv	a2,a4
80006f38:	20f78553          	fmv.s	fa0,fa5
80006f3c:	6785                	lui	a5,0x1
80006f3e:	fa078593          	addi	a1,a5,-96 # fa0 <__NOR_CFG_OPTION_segment_size__+0x3a0>
80006f42:	f0400537          	lui	a0,0xf0400
80006f46:	efefe0ef          	jal	80005644 <hpm_mcl_abz_get_theta>
    return theta;
80006f4a:	67b2                	flw	fa5,12(sp)
}
80006f4c:	20f78553          	fmv.s	fa0,fa5
80006f50:	40f2                	lw	ra,28(sp)
80006f52:	6105                	addi	sp,sp,32
80006f54:	8082                	ret

Disassembly of section .text.bdc_set_duty:

80006f56 <bdc_set_duty>:

void bdc_set_duty(float duty_percent)
{
80006f56:	7139                	addi	sp,sp,-64
80006f58:	de06                	sw	ra,60(sp)
80006f5a:	e62a                	fsw	fa0,12(sp)
    uint32_t duty_val, turn_on, turn_off;

    uint32_t turn_on_zero  = motor_reload + 1; 
80006f5c:	012007b7          	lui	a5,0x1200
80006f60:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80006f64:	0785                	addi	a5,a5,1
80006f66:	d63e                	sw	a5,44(sp)
    uint32_t turn_off_zero = 0;
80006f68:	d402                	sw	zero,40(sp)

    if (duty_percent > 100.0f) duty_percent = 100.0f;
80006f6a:	6732                	flw	fa4,12(sp)
80006f6c:	8d01a787          	flw	fa5,-1840(gp) # 80003168 <.LC3>
80006f70:	a0e797d3          	flt.s	a5,fa5,fa4
80006f74:	e391                	bnez	a5,80006f78 <.L69>
80006f76:	a021                	j	80006f7e <.L62>

80006f78 <.L69>:
80006f78:	8d01a787          	flw	fa5,-1840(gp) # 80003168 <.LC3>
80006f7c:	e63e                	fsw	fa5,12(sp)

80006f7e <.L62>:
    if (duty_percent < -100.0f) duty_percent = -100.0f;
80006f7e:	6732                	flw	fa4,12(sp)
80006f80:	8d41a787          	flw	fa5,-1836(gp) # 8000316c <.LC4>
80006f84:	a0f717d3          	flt.s	a5,fa4,fa5
80006f88:	e391                	bnez	a5,80006f8c <.L70>
80006f8a:	a021                	j	80006f92 <.L64>

80006f8c <.L70>:
80006f8c:	8d41a787          	flw	fa5,-1836(gp) # 8000316c <.LC4>
80006f90:	e63e                	fsw	fa5,12(sp)

80006f92 <.L64>:

    pwmv2_shadow_register_unlock(MOTOR_PWM);
80006f92:	f0424537          	lui	a0,0xf0424
80006f96:	ac1fc0ef          	jal	80003a56 <pwmv2_shadow_register_unlock>

    if (duty_percent >= 0.0f) {
80006f9a:	67b2                	flw	fa5,12(sp)
80006f9c:	f0000753          	fmv.w.x	fa4,zero
80006fa0:	a0f707d3          	fle.s	a5,fa4,fa5
80006fa4:	e391                	bnez	a5,80006fa8 <.L71>
80006fa6:	a8bd                	j	80007024 <.L72>

80006fa8 <.L71>:
        duty_val = (uint32_t)((motor_reload * duty_percent) / 100.0f);
80006fa8:	012007b7          	lui	a5,0x1200
80006fac:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80006fb0:	d017f753          	fcvt.s.wu	fa4,a5
80006fb4:	67b2                	flw	fa5,12(sp)
80006fb6:	10f77753          	fmul.s	fa4,fa4,fa5
80006fba:	8d01a787          	flw	fa5,-1840(gp) # 80003168 <.LC3>
80006fbe:	18f777d3          	fdiv.s	fa5,fa4,fa5
80006fc2:	c01797d3          	fcvt.wu.s	a5,fa5,rtz
80006fc6:	d23e                	sw	a5,36(sp)
        turn_on  = (motor_reload - duty_val) / 2;
80006fc8:	012007b7          	lui	a5,0x1200
80006fcc:	01c7a703          	lw	a4,28(a5) # 120001c <motor_reload>
80006fd0:	5792                	lw	a5,36(sp)
80006fd2:	40f707b3          	sub	a5,a4,a5
80006fd6:	8385                	srli	a5,a5,0x1
80006fd8:	d03e                	sw	a5,32(sp)
        turn_off = (motor_reload + duty_val) / 2;
80006fda:	012007b7          	lui	a5,0x1200
80006fde:	01c7a703          	lw	a4,28(a5) # 120001c <motor_reload>
80006fe2:	5792                	lw	a5,36(sp)
80006fe4:	97ba                	add	a5,a5,a4
80006fe6:	8385                	srli	a5,a5,0x1
80006fe8:	ce3e                	sw	a5,28(sp)
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), turn_on, 0, false);
80006fea:	4701                	li	a4,0
80006fec:	4681                	li	a3,0
80006fee:	5602                	lw	a2,32(sp)
80006ff0:	4585                	li	a1,1
80006ff2:	f0424537          	lui	a0,0xf0424
80006ff6:	3965                	jal	80006cae <pwmv2_set_shadow_val>
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), turn_off, 0, false);
80006ff8:	4701                	li	a4,0
80006ffa:	4681                	li	a3,0
80006ffc:	4672                	lw	a2,28(sp)
80006ffe:	4589                	li	a1,2
80007000:	f0424537          	lui	a0,0xf0424
80007004:	316d                	jal	80006cae <pwmv2_set_shadow_val>
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(3), turn_on_zero, 0, false);
80007006:	4701                	li	a4,0
80007008:	4681                	li	a3,0
8000700a:	5632                	lw	a2,44(sp)
8000700c:	458d                	li	a1,3
8000700e:	f0424537          	lui	a0,0xf0424
80007012:	3971                	jal	80006cae <pwmv2_set_shadow_val>
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(4), turn_off_zero, 0, false);
80007014:	4701                	li	a4,0
80007016:	4681                	li	a3,0
80007018:	5622                	lw	a2,40(sp)
8000701a:	4591                	li	a1,4
8000701c:	f0424537          	lui	a0,0xf0424
80007020:	3179                	jal	80006cae <pwmv2_set_shadow_val>
80007022:	a041                	j	800070a2 <.L68>

80007024 <.L72>:
    } else {
        duty_val = (uint32_t)((motor_reload * (-duty_percent)) / 100.0f);
80007024:	012007b7          	lui	a5,0x1200
80007028:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
8000702c:	d017f753          	fcvt.s.wu	fa4,a5
80007030:	67b2                	flw	fa5,12(sp)
80007032:	20f797d3          	fneg.s	fa5,fa5
80007036:	10f77753          	fmul.s	fa4,fa4,fa5
8000703a:	8d01a787          	flw	fa5,-1840(gp) # 80003168 <.LC3>
8000703e:	18f777d3          	fdiv.s	fa5,fa4,fa5
80007042:	c01797d3          	fcvt.wu.s	a5,fa5,rtz
80007046:	d23e                	sw	a5,36(sp)
        turn_on  = (motor_reload - duty_val) / 2;
80007048:	012007b7          	lui	a5,0x1200
8000704c:	01c7a703          	lw	a4,28(a5) # 120001c <motor_reload>
80007050:	5792                	lw	a5,36(sp)
80007052:	40f707b3          	sub	a5,a4,a5
80007056:	8385                	srli	a5,a5,0x1
80007058:	d03e                	sw	a5,32(sp)
        turn_off = (motor_reload + duty_val) / 2;
8000705a:	012007b7          	lui	a5,0x1200
8000705e:	01c7a703          	lw	a4,28(a5) # 120001c <motor_reload>
80007062:	5792                	lw	a5,36(sp)
80007064:	97ba                	add	a5,a5,a4
80007066:	8385                	srli	a5,a5,0x1
80007068:	ce3e                	sw	a5,28(sp)

        // 【关键修改】：U 相强行接地，下管常通 (0V)
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), turn_on_zero, 0, false);
8000706a:	4701                	li	a4,0
8000706c:	4681                	li	a3,0
8000706e:	5632                	lw	a2,44(sp)
80007070:	4585                	li	a1,1
80007072:	f0424537          	lui	a0,0xf0424
80007076:	3925                	jal	80006cae <pwmv2_set_shadow_val>
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), turn_off_zero, 0, false);
80007078:	4701                	li	a4,0
8000707a:	4681                	li	a3,0
8000707c:	5622                	lw	a2,40(sp)
8000707e:	4589                	li	a1,2
80007080:	f0424537          	lui	a0,0xf0424
80007084:	312d                	jal	80006cae <pwmv2_set_shadow_val>
        
        // V 相正常输出 PWM
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(3), turn_on, 0, false);
80007086:	4701                	li	a4,0
80007088:	4681                	li	a3,0
8000708a:	5602                	lw	a2,32(sp)
8000708c:	458d                	li	a1,3
8000708e:	f0424537          	lui	a0,0xf0424
80007092:	3931                	jal	80006cae <pwmv2_set_shadow_val>
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(4), turn_off, 0, false);
80007094:	4701                	li	a4,0
80007096:	4681                	li	a3,0
80007098:	4672                	lw	a2,28(sp)
8000709a:	4591                	li	a1,4
8000709c:	f0424537          	lui	a0,0xf0424
800070a0:	3139                	jal	80006cae <pwmv2_set_shadow_val>

800070a2 <.L68>:
    }

    pwmv2_shadow_register_lock(MOTOR_PWM);
800070a2:	f0424537          	lui	a0,0xf0424
800070a6:	3651                	jal	80006c2a <pwmv2_shadow_register_lock>
    pwmv2_issue_shadow_register_lock_event(MOTOR_PWM);
800070a8:	f0424537          	lui	a0,0xf0424
800070ac:	369d                	jal	80006c12 <pwmv2_issue_shadow_register_lock_event>
}
800070ae:	0001                	nop
800070b0:	50f2                	lw	ra,60(sp)
800070b2:	6121                	addi	sp,sp,64
800070b4:	8082                	ret

Disassembly of section .text.main:

800070b6 <main>:

float BOC_angle;
int main(void)
{
800070b6:	1141                	addi	sp,sp,-16
800070b8:	c606                	sw	ra,12(sp)
    board_init();
800070ba:	05f000ef          	jal	80007918 <board_init>
    init_pwm_pins(MOTOR_PWM); 
800070be:	f0424537          	lui	a0,0xf0424
800070c2:	303000ef          	jal	80007bc4 <init_pwm_pins>
    init_adc_bldc_pins();
800070c6:	2d21                	jal	800076de <init_adc_bldc_pins>
    adc_init();
800070c8:	c1bfc0ef          	jal	80003ce2 <adc_init>
    qei_init();
800070cc:	3bcd                	jal	80006ebe <qei_init>
    
    bdc_pwm_init(20000);
800070ce:	6795                	lui	a5,0x5
800070d0:	e2078513          	addi	a0,a5,-480 # 4e20 <__HEAPSIZE__+0xe20>
800070d4:	dc7fc0ef          	jal	80003e9a <bdc_pwm_init>
    motor_adc_midpoint();
800070d8:	d09fc0ef          	jal	80003de0 <motor_adc_midpoint>

800070dc <.L74>:

    while (1) {

        bdc_set_duty(-30.0f);    
800070dc:	8d81a787          	flw	fa5,-1832(gp) # 80003170 <.LC5>
800070e0:	20f78553          	fmv.s	fa0,fa5
800070e4:	3d8d                	jal	80006f56 <bdc_set_duty>
        BOC_angle = get_motor_angle();
800070e6:	3591                	jal	80006f2a <get_motor_angle>
800070e8:	20a507d3          	fmv.s	fa5,fa0
800070ec:	012007b7          	lui	a5,0x1200
800070f0:	02f7a827          	fsw	fa5,48(a5) # 1200030 <BOC_angle>
        printf("%f\n", BOC_angle); 
800070f4:	012007b7          	lui	a5,0x1200
800070f8:	0307a787          	flw	fa5,48(a5) # 1200030 <BOC_angle>
800070fc:	20f78553          	fmv.s	fa0,fa5
80007100:	f0cfe0ef          	jal	8000580c <__extendsfdf2>
80007104:	872a                	mv	a4,a0
80007106:	87ae                	mv	a5,a1
80007108:	863a                	mv	a2,a4
8000710a:	86be                	mv	a3,a5
8000710c:	8c818513          	addi	a0,gp,-1848 # 80003160 <.LC6>
80007110:	c91fe0ef          	jal	80005da0 <printf>
                
        board_delay_ms(100); 
80007114:	06400513          	li	a0,100
80007118:	01d000ef          	jal	80007934 <board_delay_ms>
        bdc_set_duty(-30.0f);    
8000711c:	b7c1                	j	800070dc <.L74>

Disassembly of section .text.reset_handler:

8000711e <reset_handler>:
        ;
    }
}

__attribute__((weak)) void reset_handler(void)
{
8000711e:	1141                	addi	sp,sp,-16
80007120:	c606                	sw	ra,12(sp)
    fencei();
80007122:	0000100f          	fence.i

    /* Call platform specific hardware initialization */
    system_init();
80007126:	87efd0ef          	jal	800041a4 <system_init>

    /* Entry function */
    MAIN_ENTRY();
8000712a:	3771                	jal	800070b6 <main>
}
8000712c:	0001                	nop
8000712e:	40b2                	lw	ra,12(sp)
80007130:	0141                	addi	sp,sp,16
80007132:	8082                	ret

Disassembly of section .text._init:

80007134 <_init>:
__attribute__((weak)) void *__dso_handle = (void *) &__dso_handle;
#endif

__attribute__((weak)) void _init(void)
{
}
80007134:	0001                	nop
80007136:	8082                	ret

Disassembly of section .text.mchtmr_isr:

80007138 <mchtmr_isr>:
}
80007138:	0001                	nop
8000713a:	8082                	ret

Disassembly of section .text.swi_isr:

8000713c <swi_isr>:
}
8000713c:	0001                	nop
8000713e:	8082                	ret

Disassembly of section .text.exception_handler:

80007140 <exception_handler>:

__attribute__((weak)) long exception_handler(long cause, long epc)
{
80007140:	1141                	addi	sp,sp,-16
80007142:	c62a                	sw	a0,12(sp)
80007144:	c42e                	sw	a1,8(sp)
    switch (cause) {
80007146:	4732                	lw	a4,12(sp)
80007148:	47bd                	li	a5,15
8000714a:	00e7ea63          	bltu	a5,a4,8000715e <.L23>
8000714e:	47b2                	lw	a5,12(sp)
80007150:	00279713          	slli	a4,a5,0x2
80007154:	8dc18793          	addi	a5,gp,-1828 # 80003174 <.L7>
80007158:	97ba                	add	a5,a5,a4
8000715a:	439c                	lw	a5,0(a5)
8000715c:	8782                	jr	a5

8000715e <.L23>:
    case MCAUSE_LOAD_PAGE_FAULT:
        break;
    case MCAUSE_STORE_AMO_PAGE_FAULT:
        break;
    default:
        break;
8000715e:	0001                	nop
    }
    /* Unhandled Trap */
    return epc;
80007160:	47a2                	lw	a5,8(sp)
}
80007162:	853e                	mv	a0,a5
80007164:	0141                	addi	sp,sp,16
80007166:	8082                	ret

Disassembly of section .text.enable_plic_feature:

80007168 <enable_plic_feature>:
{
80007168:	1141                	addi	sp,sp,-16
    uint32_t plic_feature = 0;
8000716a:	c602                	sw	zero,12(sp)
    plic_feature |= HPM_PLIC_FEATURE_VECTORED_MODE;
8000716c:	47b2                	lw	a5,12(sp)
8000716e:	0027e793          	ori	a5,a5,2
80007172:	c63e                	sw	a5,12(sp)
    plic_feature |= HPM_PLIC_FEATURE_PREEMPTIVE_PRIORITY_IRQ;
80007174:	47b2                	lw	a5,12(sp)
80007176:	0017e793          	ori	a5,a5,1
8000717a:	c63e                	sw	a5,12(sp)
8000717c:	e40007b7          	lui	a5,0xe4000
80007180:	c43e                	sw	a5,8(sp)
80007182:	47b2                	lw	a5,12(sp)
80007184:	c23e                	sw	a5,4(sp)

80007186 <.LBB14>:
    *(volatile uint32_t *)(base + HPM_PLIC_FEATURE_OFFSET) = feature;
80007186:	47a2                	lw	a5,8(sp)
80007188:	4712                	lw	a4,4(sp)
8000718a:	c398                	sw	a4,0(a5)
}
8000718c:	0001                	nop

8000718e <.LBE14>:
}
8000718e:	0001                	nop
80007190:	0141                	addi	sp,sp,16
80007192:	8082                	ret

Disassembly of section .text.sysctl_clock_target_is_busy:

80007194 <sysctl_clock_target_is_busy>:
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] clock target clock
 * @return true if target clock is busy
 */
static inline bool sysctl_clock_target_is_busy(SYSCTL_Type *ptr, uint32_t clock)
{
80007194:	1141                	addi	sp,sp,-16
80007196:	c62a                	sw	a0,12(sp)
80007198:	c42e                	sw	a1,8(sp)
    return ptr->CLOCK[clock] & SYSCTL_CLOCK_LOC_BUSY_MASK;
8000719a:	4732                	lw	a4,12(sp)
8000719c:	47a2                	lw	a5,8(sp)
8000719e:	60078793          	addi	a5,a5,1536 # e4000600 <__FLASH_segment_end__+0x63000600>
800071a2:	078a                	slli	a5,a5,0x2
800071a4:	97ba                	add	a5,a5,a4
800071a6:	4398                	lw	a4,0(a5)
800071a8:	400007b7          	lui	a5,0x40000
800071ac:	8ff9                	and	a5,a5,a4
800071ae:	00f037b3          	snez	a5,a5
800071b2:	0ff7f793          	zext.b	a5,a5
}
800071b6:	853e                	mv	a0,a5
800071b8:	0141                	addi	sp,sp,16
800071ba:	8082                	ret

Disassembly of section .text.sysctl_enable_group_resource:

800071bc <sysctl_enable_group_resource>:
{
800071bc:	7179                	addi	sp,sp,-48
800071be:	d606                	sw	ra,44(sp)
800071c0:	c62a                	sw	a0,12(sp)
800071c2:	87ae                	mv	a5,a1
800071c4:	8736                	mv	a4,a3
800071c6:	00f105a3          	sb	a5,11(sp)
800071ca:	87b2                	mv	a5,a2
800071cc:	00f11423          	sh	a5,8(sp)
800071d0:	87ba                	mv	a5,a4
800071d2:	00f10523          	sb	a5,10(sp)
    if (linkable_resource < sysctl_resource_linkable_start) {
800071d6:	00815703          	lhu	a4,8(sp)
800071da:	0ff00793          	li	a5,255
800071de:	00e7e463          	bltu	a5,a4,800071e6 <.L59>
        return status_invalid_argument;
800071e2:	4789                	li	a5,2
800071e4:	a8e5                	j	800072dc <.L60>

800071e6 <.L59>:
    index = (linkable_resource - sysctl_resource_linkable_start) / 32;
800071e6:	00815783          	lhu	a5,8(sp)
800071ea:	f0078793          	addi	a5,a5,-256 # 3fffff00 <_extram_size+0x3dffff00>
800071ee:	41f7d713          	srai	a4,a5,0x1f
800071f2:	8b7d                	andi	a4,a4,31
800071f4:	97ba                	add	a5,a5,a4
800071f6:	8795                	srai	a5,a5,0x5
800071f8:	ce3e                	sw	a5,28(sp)
    offset = (linkable_resource - sysctl_resource_linkable_start) % 32;
800071fa:	00815783          	lhu	a5,8(sp)
800071fe:	f0078713          	addi	a4,a5,-256
80007202:	41f75793          	srai	a5,a4,0x1f
80007206:	83ed                	srli	a5,a5,0x1b
80007208:	973e                	add	a4,a4,a5
8000720a:	8b7d                	andi	a4,a4,31
8000720c:	40f707b3          	sub	a5,a4,a5
80007210:	cc3e                	sw	a5,24(sp)
    switch (group) {
80007212:	00b14783          	lbu	a5,11(sp)
80007216:	c789                	beqz	a5,80007220 <.L61>
80007218:	4705                	li	a4,1
8000721a:	04e78f63          	beq	a5,a4,80007278 <.L62>
8000721e:	a84d                	j	800072d0 <.L73>

80007220 <.L61>:
        ptr->GROUP0[index].VALUE = (ptr->GROUP0[index].VALUE & ~(1UL << offset)) | (enable ? (1UL << offset) : 0);
80007220:	4732                	lw	a4,12(sp)
80007222:	47f2                	lw	a5,28(sp)
80007224:	08078793          	addi	a5,a5,128
80007228:	0792                	slli	a5,a5,0x4
8000722a:	97ba                	add	a5,a5,a4
8000722c:	4398                	lw	a4,0(a5)
8000722e:	47e2                	lw	a5,24(sp)
80007230:	4685                	li	a3,1
80007232:	00f697b3          	sll	a5,a3,a5
80007236:	fff7c793          	not	a5,a5
8000723a:	8f7d                	and	a4,a4,a5
8000723c:	00a14783          	lbu	a5,10(sp)
80007240:	c791                	beqz	a5,8000724c <.L64>
80007242:	47e2                	lw	a5,24(sp)
80007244:	4685                	li	a3,1
80007246:	00f697b3          	sll	a5,a3,a5
8000724a:	a011                	j	8000724e <.L65>

8000724c <.L64>:
8000724c:	4781                	li	a5,0

8000724e <.L65>:
8000724e:	8f5d                	or	a4,a4,a5
80007250:	46b2                	lw	a3,12(sp)
80007252:	47f2                	lw	a5,28(sp)
80007254:	08078793          	addi	a5,a5,128
80007258:	0792                	slli	a5,a5,0x4
8000725a:	97b6                	add	a5,a5,a3
8000725c:	c398                	sw	a4,0(a5)
        if (enable) {
8000725e:	00a14783          	lbu	a5,10(sp)
80007262:	cbad                	beqz	a5,800072d4 <.L74>
            while (sysctl_resource_target_is_busy(ptr, linkable_resource)) {
80007264:	0001                	nop

80007266 <.L67>:
80007266:	00815783          	lhu	a5,8(sp)
8000726a:	85be                	mv	a1,a5
8000726c:	4532                	lw	a0,12(sp)
8000726e:	f8dfc0ef          	jal	800041fa <sysctl_resource_target_is_busy>
80007272:	87aa                	mv	a5,a0
80007274:	fbed                	bnez	a5,80007266 <.L67>
        break;
80007276:	a8b9                	j	800072d4 <.L74>

80007278 <.L62>:
        ptr->GROUP1[index].VALUE = (ptr->GROUP1[index].VALUE & ~(1UL << offset)) | (enable ? (1UL << offset) : 0);
80007278:	4732                	lw	a4,12(sp)
8000727a:	47f2                	lw	a5,28(sp)
8000727c:	08478793          	addi	a5,a5,132
80007280:	0792                	slli	a5,a5,0x4
80007282:	97ba                	add	a5,a5,a4
80007284:	4398                	lw	a4,0(a5)
80007286:	47e2                	lw	a5,24(sp)
80007288:	4685                	li	a3,1
8000728a:	00f697b3          	sll	a5,a3,a5
8000728e:	fff7c793          	not	a5,a5
80007292:	8f7d                	and	a4,a4,a5
80007294:	00a14783          	lbu	a5,10(sp)
80007298:	c791                	beqz	a5,800072a4 <.L69>
8000729a:	47e2                	lw	a5,24(sp)
8000729c:	4685                	li	a3,1
8000729e:	00f697b3          	sll	a5,a3,a5
800072a2:	a011                	j	800072a6 <.L70>

800072a4 <.L69>:
800072a4:	4781                	li	a5,0

800072a6 <.L70>:
800072a6:	8f5d                	or	a4,a4,a5
800072a8:	46b2                	lw	a3,12(sp)
800072aa:	47f2                	lw	a5,28(sp)
800072ac:	08478793          	addi	a5,a5,132
800072b0:	0792                	slli	a5,a5,0x4
800072b2:	97b6                	add	a5,a5,a3
800072b4:	c398                	sw	a4,0(a5)
        if (enable) {
800072b6:	00a14783          	lbu	a5,10(sp)
800072ba:	cf99                	beqz	a5,800072d8 <.L75>
            while (sysctl_resource_target_is_busy(ptr, linkable_resource)) {
800072bc:	0001                	nop

800072be <.L72>:
800072be:	00815783          	lhu	a5,8(sp)
800072c2:	85be                	mv	a1,a5
800072c4:	4532                	lw	a0,12(sp)
800072c6:	f35fc0ef          	jal	800041fa <sysctl_resource_target_is_busy>
800072ca:	87aa                	mv	a5,a0
800072cc:	fbed                	bnez	a5,800072be <.L72>
        break;
800072ce:	a029                	j	800072d8 <.L75>

800072d0 <.L73>:
        return status_invalid_argument;
800072d0:	4789                	li	a5,2
800072d2:	a029                	j	800072dc <.L60>

800072d4 <.L74>:
        break;
800072d4:	0001                	nop
800072d6:	a011                	j	800072da <.L68>

800072d8 <.L75>:
        break;
800072d8:	0001                	nop

800072da <.L68>:
    return status_success;
800072da:	4781                	li	a5,0

800072dc <.L60>:
}
800072dc:	853e                	mv	a0,a5
800072de:	50b2                	lw	ra,44(sp)
800072e0:	6145                	addi	sp,sp,48
800072e2:	8082                	ret

Disassembly of section .text.clock_get_frequency:

800072e4 <clock_get_frequency>:
{
800072e4:	7179                	addi	sp,sp,-48
800072e6:	d606                	sw	ra,44(sp)
800072e8:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
800072ea:	ce02                	sw	zero,28(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
800072ec:	47b2                	lw	a5,12(sp)
800072ee:	83a1                	srli	a5,a5,0x8
800072f0:	0ff7f793          	zext.b	a5,a5
800072f4:	cc3e                	sw	a5,24(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
800072f6:	47b2                	lw	a5,12(sp)
800072f8:	0ff7f793          	zext.b	a5,a5
800072fc:	ca3e                	sw	a5,20(sp)
    switch (clk_src_type) {
800072fe:	4762                	lw	a4,24(sp)
80007300:	47b5                	li	a5,13
80007302:	0ae7e363          	bltu	a5,a4,800073a8 <.L16>
80007306:	47e2                	lw	a5,24(sp)
80007308:	00279713          	slli	a4,a5,0x2
8000730c:	92c18793          	addi	a5,gp,-1748 # 800031c4 <.L18>
80007310:	97ba                	add	a5,a5,a4
80007312:	439c                	lw	a5,0(a5)
80007314:	8782                	jr	a5

80007316 <.L31>:
        clk_freq = get_frequency_for_ip_in_common_group((clock_node_t) node_or_instance);
80007316:	47d2                	lw	a5,20(sp)
80007318:	0ff7f793          	zext.b	a5,a5
8000731c:	853e                	mv	a0,a5
8000731e:	8c2fd0ef          	jal	800043e0 <get_frequency_for_ip_in_common_group>
80007322:	ce2a                	sw	a0,28(sp)
        break;
80007324:	a061                	j	800073ac <.L32>

80007326 <.L30>:
        clk_freq = get_frequency_for_adc(node_or_instance);
80007326:	4552                	lw	a0,20(sp)
80007328:	2079                	jal	800073b6 <.LFE150>
8000732a:	ce2a                	sw	a0,28(sp)
        break;
8000732c:	a041                	j	800073ac <.L32>

8000732e <.L29>:
        clk_freq = get_frequency_for_i2s(node_or_instance);
8000732e:	4552                	lw	a0,20(sp)
80007330:	91cfd0ef          	jal	8000444c <get_frequency_for_i2s>
80007334:	ce2a                	sw	a0,28(sp)
        break;
80007336:	a89d                	j	800073ac <.L32>

80007338 <.L28>:
        clk_freq = get_frequency_for_ewdg(node_or_instance);
80007338:	4552                	lw	a0,20(sp)
8000733a:	2231                	jal	80007446 <get_frequency_for_ewdg>
8000733c:	ce2a                	sw	a0,28(sp)
        break;
8000733e:	a0bd                	j	800073ac <.L32>

80007340 <.L21>:
        clk_freq = get_frequency_for_pewdg();
80007340:	2a2d                	jal	8000747a <get_frequency_for_pewdg>
80007342:	ce2a                	sw	a0,28(sp)
        break;
80007344:	a0a5                	j	800073ac <.L32>

80007346 <.L22>:
        clk_freq = FREQ_PRESET1_OSC0_CLK0;
80007346:	016e37b7          	lui	a5,0x16e3
8000734a:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
8000734e:	ce3e                	sw	a5,28(sp)
        break;
80007350:	a8b1                	j	800073ac <.L32>

80007352 <.L27>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_ahb0);
80007352:	4511                	li	a0,4
80007354:	88cfd0ef          	jal	800043e0 <get_frequency_for_ip_in_common_group>
80007358:	ce2a                	sw	a0,28(sp)
        break;
8000735a:	a889                	j	800073ac <.L32>

8000735c <.L26>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axif);
8000735c:	4515                	li	a0,5
8000735e:	882fd0ef          	jal	800043e0 <get_frequency_for_ip_in_common_group>
80007362:	ce2a                	sw	a0,28(sp)
        break;
80007364:	a0a1                	j	800073ac <.L32>

80007366 <.L25>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axis);
80007366:	4519                	li	a0,6
80007368:	878fd0ef          	jal	800043e0 <get_frequency_for_ip_in_common_group>
8000736c:	ce2a                	sw	a0,28(sp)
        break;
8000736e:	a83d                	j	800073ac <.L32>

80007370 <.L24>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axic);
80007370:	451d                	li	a0,7
80007372:	86efd0ef          	jal	800043e0 <get_frequency_for_ip_in_common_group>
80007376:	ce2a                	sw	a0,28(sp)
        break;
80007378:	a815                	j	800073ac <.L32>

8000737a <.L23>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axin);
8000737a:	4521                	li	a0,8
8000737c:	864fd0ef          	jal	800043e0 <get_frequency_for_ip_in_common_group>
80007380:	ce2a                	sw	a0,28(sp)
        break;
80007382:	a02d                	j	800073ac <.L32>

80007384 <.L20>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_cpu0);
80007384:	4501                	li	a0,0
80007386:	85afd0ef          	jal	800043e0 <get_frequency_for_ip_in_common_group>
8000738a:	ce2a                	sw	a0,28(sp)
        break;
8000738c:	a005                	j	800073ac <.L32>

8000738e <.L19>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_cpu1);
8000738e:	4509                	li	a0,2
80007390:	850fd0ef          	jal	800043e0 <get_frequency_for_ip_in_common_group>
80007394:	ce2a                	sw	a0,28(sp)
        break;
80007396:	a819                	j	800073ac <.L32>

80007398 <.L17>:
        clk_freq = get_frequency_for_source((clock_source_t) node_or_instance);
80007398:	47d2                	lw	a5,20(sp)
8000739a:	0ff7f793          	zext.b	a5,a5
8000739e:	853e                	mv	a0,a5
800073a0:	f93fc0ef          	jal	80004332 <get_frequency_for_source>
800073a4:	ce2a                	sw	a0,28(sp)
        break;
800073a6:	a019                	j	800073ac <.L32>

800073a8 <.L16>:
        clk_freq = 0UL;
800073a8:	ce02                	sw	zero,28(sp)
        break;
800073aa:	0001                	nop

800073ac <.L32>:
    return clk_freq;
800073ac:	47f2                	lw	a5,28(sp)
}
800073ae:	853e                	mv	a0,a5
800073b0:	50b2                	lw	ra,44(sp)
800073b2:	6145                	addi	sp,sp,48
800073b4:	8082                	ret

Disassembly of section .text.get_frequency_for_adc:

800073b6 <get_frequency_for_adc>:
{
800073b6:	7179                	addi	sp,sp,-48
800073b8:	d606                	sw	ra,44(sp)
800073ba:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
800073bc:	ce02                	sw	zero,28(sp)
    bool is_mux_valid = false;
800073be:	00010da3          	sb	zero,27(sp)
    clock_node_t node = clock_node_end;
800073c2:	04f00793          	li	a5,79
800073c6:	00f10d23          	sb	a5,26(sp)
    if (instance < ADC_INSTANCE_NUM) {
800073ca:	4732                	lw	a4,12(sp)
800073cc:	478d                	li	a5,3
800073ce:	02e7ec63          	bltu	a5,a4,80007406 <.L51>

800073d2 <.LBB7>:
        uint32_t mux_in_reg = SYSCTL_ADCCLK_MUX_GET(HPM_SYSCTL->ADCCLK[instance]);
800073d2:	f4000737          	lui	a4,0xf4000
800073d6:	47b2                	lw	a5,12(sp)
800073d8:	70078793          	addi	a5,a5,1792
800073dc:	078a                	slli	a5,a5,0x2
800073de:	97ba                	add	a5,a5,a4
800073e0:	439c                	lw	a5,0(a5)
800073e2:	83a1                	srli	a5,a5,0x8
800073e4:	8b85                	andi	a5,a5,1
800073e6:	ca3e                	sw	a5,20(sp)
        if (mux_in_reg < ARRAY_SIZE(s_adc_clk_mux_node)) {
800073e8:	4752                	lw	a4,20(sp)
800073ea:	4785                	li	a5,1
800073ec:	00e7ed63          	bltu	a5,a4,80007406 <.L51>
            node = s_adc_clk_mux_node[mux_in_reg];
800073f0:	c5418713          	addi	a4,gp,-940 # 800034ec <s_adc_clk_mux_node>
800073f4:	47d2                	lw	a5,20(sp)
800073f6:	97ba                	add	a5,a5,a4
800073f8:	0007c783          	lbu	a5,0(a5)
800073fc:	00f10d23          	sb	a5,26(sp)
            is_mux_valid = true;
80007400:	4785                	li	a5,1
80007402:	00f10da3          	sb	a5,27(sp)

80007406 <.L51>:
    if (is_mux_valid) {
80007406:	01b14783          	lbu	a5,27(sp)
8000740a:	cb8d                	beqz	a5,8000743c <.L52>
        if (node == clock_node_ahb0) {
8000740c:	01a14703          	lbu	a4,26(sp)
80007410:	4791                	li	a5,4
80007412:	00f71763          	bne	a4,a5,80007420 <.L53>
            clk_freq = get_frequency_for_ip_in_common_group(clock_node_ahb0);
80007416:	4511                	li	a0,4
80007418:	fc9fc0ef          	jal	800043e0 <get_frequency_for_ip_in_common_group>
8000741c:	ce2a                	sw	a0,28(sp)
8000741e:	a839                	j	8000743c <.L52>

80007420 <.L53>:
            node += instance;
80007420:	47b2                	lw	a5,12(sp)
80007422:	0ff7f793          	zext.b	a5,a5
80007426:	01a14703          	lbu	a4,26(sp)
8000742a:	97ba                	add	a5,a5,a4
8000742c:	00f10d23          	sb	a5,26(sp)
            clk_freq = get_frequency_for_ip_in_common_group(node);
80007430:	01a14783          	lbu	a5,26(sp)
80007434:	853e                	mv	a0,a5
80007436:	fabfc0ef          	jal	800043e0 <get_frequency_for_ip_in_common_group>
8000743a:	ce2a                	sw	a0,28(sp)

8000743c <.L52>:
    return clk_freq;
8000743c:	47f2                	lw	a5,28(sp)
}
8000743e:	853e                	mv	a0,a5
80007440:	50b2                	lw	ra,44(sp)
80007442:	6145                	addi	sp,sp,48
80007444:	8082                	ret

Disassembly of section .text.get_frequency_for_ewdg:

80007446 <get_frequency_for_ewdg>:
{
80007446:	7179                	addi	sp,sp,-48
80007448:	d606                	sw	ra,44(sp)
8000744a:	c62a                	sw	a0,12(sp)
    if (EWDG_CTRL0_CLK_SEL_GET(s_wdgs[instance]->CTRL0) == 0) {
8000744c:	91c18713          	addi	a4,gp,-1764 # 800031b4 <s_wdgs>
80007450:	47b2                	lw	a5,12(sp)
80007452:	078a                	slli	a5,a5,0x2
80007454:	97ba                	add	a5,a5,a4
80007456:	439c                	lw	a5,0(a5)
80007458:	4398                	lw	a4,0(a5)
8000745a:	200007b7          	lui	a5,0x20000
8000745e:	8ff9                	and	a5,a5,a4
80007460:	e791                	bnez	a5,8000746c <.L62>
        freq_in_hz = get_frequency_for_ip_in_common_group(clock_node_ahb0);
80007462:	4511                	li	a0,4
80007464:	f7dfc0ef          	jal	800043e0 <get_frequency_for_ip_in_common_group>
80007468:	ce2a                	sw	a0,28(sp)
8000746a:	a019                	j	80007470 <.L63>

8000746c <.L62>:
        freq_in_hz = FREQ_32KHz;
8000746c:	67a1                	lui	a5,0x8
8000746e:	ce3e                	sw	a5,28(sp)

80007470 <.L63>:
    return freq_in_hz;
80007470:	47f2                	lw	a5,28(sp)
}
80007472:	853e                	mv	a0,a5
80007474:	50b2                	lw	ra,44(sp)
80007476:	6145                	addi	sp,sp,48
80007478:	8082                	ret

Disassembly of section .text.get_frequency_for_pewdg:

8000747a <get_frequency_for_pewdg>:
{
8000747a:	1141                	addi	sp,sp,-16
    if (EWDG_CTRL0_CLK_SEL_GET(HPM_PEWDG->CTRL0) == 0) {
8000747c:	f41287b7          	lui	a5,0xf4128
80007480:	4398                	lw	a4,0(a5)
80007482:	200007b7          	lui	a5,0x20000
80007486:	8ff9                	and	a5,a5,a4
80007488:	e799                	bnez	a5,80007496 <.L66>
        freq_in_hz = FREQ_PRESET1_OSC0_CLK0;
8000748a:	016e37b7          	lui	a5,0x16e3
8000748e:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80007492:	c63e                	sw	a5,12(sp)
80007494:	a019                	j	8000749a <.L67>

80007496 <.L66>:
        freq_in_hz = FREQ_32KHz;
80007496:	67a1                	lui	a5,0x8
80007498:	c63e                	sw	a5,12(sp)

8000749a <.L67>:
    return freq_in_hz;
8000749a:	47b2                	lw	a5,12(sp)
}
8000749c:	853e                	mv	a0,a5
8000749e:	0141                	addi	sp,sp,16
800074a0:	8082                	ret

Disassembly of section .text.clock_set_source_divider:

800074a2 <clock_set_source_divider>:
{
800074a2:	7179                	addi	sp,sp,-48
800074a4:	d606                	sw	ra,44(sp)
800074a6:	c62a                	sw	a0,12(sp)
800074a8:	87ae                	mv	a5,a1
800074aa:	c232                	sw	a2,4(sp)
800074ac:	00f105a3          	sb	a5,11(sp)
    hpm_stat_t status = status_success;
800074b0:	ce02                	sw	zero,28(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
800074b2:	47b2                	lw	a5,12(sp)
800074b4:	83a1                	srli	a5,a5,0x8
800074b6:	0ff7f793          	zext.b	a5,a5
800074ba:	cc3e                	sw	a5,24(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
800074bc:	47b2                	lw	a5,12(sp)
800074be:	0ff7f793          	zext.b	a5,a5
800074c2:	ca3e                	sw	a5,20(sp)
    switch (clk_src_type) {
800074c4:	4762                	lw	a4,24(sp)
800074c6:	47b5                	li	a5,13
800074c8:	0ae7e563          	bltu	a5,a4,80007572 <.L129>
800074cc:	47e2                	lw	a5,24(sp)
800074ce:	00279713          	slli	a4,a5,0x2
800074d2:	98418793          	addi	a5,gp,-1660 # 8000321c <.L131>
800074d6:	97ba                	add	a5,a5,a4
800074d8:	439c                	lw	a5,0(a5)
800074da:	8782                	jr	a5

800074dc <.L140>:
        if ((div < 1U) || (div > 256U)) {
800074dc:	4792                	lw	a5,4(sp)
800074de:	c791                	beqz	a5,800074ea <.L141>
800074e0:	4712                	lw	a4,4(sp)
800074e2:	10000793          	li	a5,256
800074e6:	00e7f763          	bgeu	a5,a4,800074f4 <.L142>

800074ea <.L141>:
            status = status_clk_div_invalid;
800074ea:	6795                	lui	a5,0x5
800074ec:	5f078793          	addi	a5,a5,1520 # 55f0 <__HEAPSIZE__+0x15f0>
800074f0:	ce3e                	sw	a5,28(sp)
        break;
800074f2:	a069                	j	8000757c <.L144>

800074f4 <.L142>:
            clock_source_t source = GET_CLOCK_SOURCE_FROM_CLK_SRC(src);
800074f4:	00b14783          	lbu	a5,11(sp)
800074f8:	8bbd                	andi	a5,a5,15
800074fa:	00f109a3          	sb	a5,19(sp)
            sysctl_config_clock(HPM_SYSCTL, (clock_node_t) node_or_instance, source, div);
800074fe:	47d2                	lw	a5,20(sp)
80007500:	0ff7f793          	zext.b	a5,a5
80007504:	01314703          	lbu	a4,19(sp)
80007508:	4692                	lw	a3,4(sp)
8000750a:	863a                	mv	a2,a4
8000750c:	85be                	mv	a1,a5
8000750e:	f4000537          	lui	a0,0xf4000
80007512:	d13fc0ef          	jal	80004224 <sysctl_config_clock>

80007516 <.LBE12>:
        break;
80007516:	a09d                	j	8000757c <.L144>

80007518 <.L130>:
        status = status_clk_operation_unsupported;
80007518:	6795                	lui	a5,0x5
8000751a:	5f378793          	addi	a5,a5,1523 # 55f3 <__HEAPSIZE__+0x15f3>
8000751e:	ce3e                	sw	a5,28(sp)
        break;
80007520:	a8b1                	j	8000757c <.L144>

80007522 <.L134>:
        status = status_clk_fixed;
80007522:	6795                	lui	a5,0x5
80007524:	5fb78793          	addi	a5,a5,1531 # 55fb <__HEAPSIZE__+0x15fb>
80007528:	ce3e                	sw	a5,28(sp)
        break;
8000752a:	a889                	j	8000757c <.L144>

8000752c <.L139>:
        status = status_clk_shared_ahb;
8000752c:	6795                	lui	a5,0x5
8000752e:	5f478793          	addi	a5,a5,1524 # 55f4 <__HEAPSIZE__+0x15f4>
80007532:	ce3e                	sw	a5,28(sp)
        break;
80007534:	a0a1                	j	8000757c <.L144>

80007536 <.L138>:
        status = status_clk_shared_axif;
80007536:	6795                	lui	a5,0x5
80007538:	5f578793          	addi	a5,a5,1525 # 55f5 <__HEAPSIZE__+0x15f5>
8000753c:	ce3e                	sw	a5,28(sp)
        break;
8000753e:	a83d                	j	8000757c <.L144>

80007540 <.L137>:
        status = status_clk_shared_axis;
80007540:	6795                	lui	a5,0x5
80007542:	5f678793          	addi	a5,a5,1526 # 55f6 <__HEAPSIZE__+0x15f6>
80007546:	ce3e                	sw	a5,28(sp)
        break;
80007548:	a815                	j	8000757c <.L144>

8000754a <.L136>:
        status = status_clk_shared_axic;
8000754a:	6795                	lui	a5,0x5
8000754c:	5f778793          	addi	a5,a5,1527 # 55f7 <__HEAPSIZE__+0x15f7>
80007550:	ce3e                	sw	a5,28(sp)
        break;
80007552:	a02d                	j	8000757c <.L144>

80007554 <.L135>:
        status = status_clk_shared_axin;
80007554:	6795                	lui	a5,0x5
80007556:	5f878793          	addi	a5,a5,1528 # 55f8 <__HEAPSIZE__+0x15f8>
8000755a:	ce3e                	sw	a5,28(sp)
        break;
8000755c:	a005                	j	8000757c <.L144>

8000755e <.L133>:
        status = status_clk_shared_cpu0;
8000755e:	6795                	lui	a5,0x5
80007560:	5f978793          	addi	a5,a5,1529 # 55f9 <__HEAPSIZE__+0x15f9>
80007564:	ce3e                	sw	a5,28(sp)
        break;
80007566:	a819                	j	8000757c <.L144>

80007568 <.L132>:
        status = status_clk_shared_cpu1;
80007568:	6795                	lui	a5,0x5
8000756a:	5fa78793          	addi	a5,a5,1530 # 55fa <__HEAPSIZE__+0x15fa>
8000756e:	ce3e                	sw	a5,28(sp)
        break;
80007570:	a031                	j	8000757c <.L144>

80007572 <.L129>:
        status = status_clk_src_invalid;
80007572:	6795                	lui	a5,0x5
80007574:	5f178793          	addi	a5,a5,1521 # 55f1 <__HEAPSIZE__+0x15f1>
80007578:	ce3e                	sw	a5,28(sp)
        break;
8000757a:	0001                	nop

8000757c <.L144>:
    return status;
8000757c:	47f2                	lw	a5,28(sp)
}
8000757e:	853e                	mv	a0,a5
80007580:	50b2                	lw	ra,44(sp)
80007582:	6145                	addi	sp,sp,48
80007584:	8082                	ret

Disassembly of section .text.clock_connect_group_to_cpu:

80007586 <clock_connect_group_to_cpu>:
{
80007586:	1141                	addi	sp,sp,-16
80007588:	c62a                	sw	a0,12(sp)
8000758a:	c42e                	sw	a1,8(sp)
    if (cpu < 2U) {
8000758c:	4722                	lw	a4,8(sp)
8000758e:	4785                	li	a5,1
80007590:	00e7ee63          	bltu	a5,a4,800075ac <.L164>
        HPM_SYSCTL->AFFILIATE[cpu].SET = (1UL << group);
80007594:	f40006b7          	lui	a3,0xf4000
80007598:	47b2                	lw	a5,12(sp)
8000759a:	4705                	li	a4,1
8000759c:	00f71733          	sll	a4,a4,a5
800075a0:	47a2                	lw	a5,8(sp)
800075a2:	09078793          	addi	a5,a5,144
800075a6:	0792                	slli	a5,a5,0x4
800075a8:	97b6                	add	a5,a5,a3
800075aa:	c3d8                	sw	a4,4(a5)

800075ac <.L164>:
}
800075ac:	0001                	nop
800075ae:	0141                	addi	sp,sp,16
800075b0:	8082                	ret

Disassembly of section .text.clock_get_core_clock_ticks_per_ms:

800075b2 <clock_get_core_clock_ticks_per_ms>:
{
800075b2:	1141                	addi	sp,sp,-16
800075b4:	c606                	sw	ra,12(sp)
    if (hpm_core_clock == 0U) {
800075b6:	012007b7          	lui	a5,0x1200
800075ba:	0207a783          	lw	a5,32(a5) # 1200020 <hpm_core_clock>
800075be:	e399                	bnez	a5,800075c4 <.L172>
        clock_update_core_clock();
800075c0:	84afd0ef          	jal	8000460a <clock_update_core_clock>

800075c4 <.L172>:
    return (hpm_core_clock + FREQ_1KHz - 1U) / FREQ_1KHz;
800075c4:	012007b7          	lui	a5,0x1200
800075c8:	0207a783          	lw	a5,32(a5) # 1200020 <hpm_core_clock>
800075cc:	3e778713          	addi	a4,a5,999
800075d0:	106257b7          	lui	a5,0x10625
800075d4:	dd378793          	addi	a5,a5,-557 # 10624dd3 <_extram_size+0xe624dd3>
800075d8:	02f737b3          	mulhu	a5,a4,a5
800075dc:	8399                	srli	a5,a5,0x6
}
800075de:	853e                	mv	a0,a5
800075e0:	40b2                	lw	ra,12(sp)
800075e2:	0141                	addi	sp,sp,16
800075e4:	8082                	ret

Disassembly of section .text.l1c_dc_invalidate_all:

800075e6 <l1c_dc_invalidate_all>:
{
800075e6:	1141                	addi	sp,sp,-16
800075e8:	47dd                	li	a5,23
800075ea:	00f107a3          	sb	a5,15(sp)

800075ee <.LBB68>:
}

/* send command */
ATTR_ALWAYS_INLINE static inline void l1c_cctl_cmd(uint8_t cmd)
{
    write_csr(CSR_MCCTLCOMMAND, cmd);
800075ee:	00f14783          	lbu	a5,15(sp)
800075f2:	7cc79073          	csrw	0x7cc,a5
}
800075f6:	0001                	nop

800075f8 <.LBE68>:
}
800075f8:	0001                	nop
800075fa:	0141                	addi	sp,sp,16
800075fc:	8082                	ret

Disassembly of section .text.init_uart0_pins:

800075fe <init_uart0_pins>:
#include "board.h"


void init_uart0_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PA00].FUNC_CTL = IOC_PA00_FUNC_CTL_UART0_TXD;
800075fe:	f40407b7          	lui	a5,0xf4040
80007602:	4709                	li	a4,2
80007604:	c398                	sw	a4,0(a5)

    HPM_IOC->PAD[IOC_PAD_PA01].FUNC_CTL = IOC_PA01_FUNC_CTL_UART0_RXD;
80007606:	f40407b7          	lui	a5,0xf4040
8000760a:	4709                	li	a4,2
8000760c:	c798                	sw	a4,8(a5)
}
8000760e:	0001                	nop
80007610:	8082                	ret

Disassembly of section .text.init_uart1_pins:

80007612 <init_uart1_pins>:

void init_uart1_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PY07].FUNC_CTL = IOC_PY07_FUNC_CTL_UART1_TXD;
80007612:	f4040737          	lui	a4,0xf4040
80007616:	6785                	lui	a5,0x1
80007618:	97ba                	add	a5,a5,a4
8000761a:	4709                	li	a4,2
8000761c:	e2e7ac23          	sw	a4,-456(a5) # e38 <__NOR_CFG_OPTION_segment_size__+0x238>
    HPM_PIOC->PAD[IOC_PAD_PY07].FUNC_CTL = PIOC_PY07_FUNC_CTL_SOC_PY_07;
80007620:	f4118737          	lui	a4,0xf4118
80007624:	6785                	lui	a5,0x1
80007626:	97ba                	add	a5,a5,a4
80007628:	470d                	li	a4,3
8000762a:	e2e7ac23          	sw	a4,-456(a5) # e38 <__NOR_CFG_OPTION_segment_size__+0x238>

    HPM_IOC->PAD[IOC_PAD_PY06].FUNC_CTL = IOC_PY06_FUNC_CTL_UART1_RXD;
8000762e:	f4040737          	lui	a4,0xf4040
80007632:	6785                	lui	a5,0x1
80007634:	97ba                	add	a5,a5,a4
80007636:	4709                	li	a4,2
80007638:	e2e7a823          	sw	a4,-464(a5) # e30 <__NOR_CFG_OPTION_segment_size__+0x230>
    HPM_PIOC->PAD[IOC_PAD_PY06].FUNC_CTL = PIOC_PY06_FUNC_CTL_SOC_PY_06;
8000763c:	f4118737          	lui	a4,0xf4118
80007640:	6785                	lui	a5,0x1
80007642:	97ba                	add	a5,a5,a4
80007644:	470d                	li	a4,3
80007646:	e2e7a823          	sw	a4,-464(a5) # e30 <__NOR_CFG_OPTION_segment_size__+0x230>
}
8000764a:	0001                	nop
8000764c:	8082                	ret

Disassembly of section .text.init_uart14_pins:

8000764e <init_uart14_pins>:

void init_uart14_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PF24].FUNC_CTL = IOC_PF24_FUNC_CTL_UART14_TXD;
8000764e:	f40407b7          	lui	a5,0xf4040
80007652:	4709                	li	a4,2
80007654:	5ce7a023          	sw	a4,1472(a5) # f40405c0 <__AHB_SRAM_segment_end__+0x3e385c0>

    HPM_IOC->PAD[IOC_PAD_PF25].FUNC_CTL = IOC_PF25_FUNC_CTL_UART14_RXD;
80007658:	f40407b7          	lui	a5,0xf4040
8000765c:	4709                	li	a4,2
8000765e:	5ce7a423          	sw	a4,1480(a5) # f40405c8 <__AHB_SRAM_segment_end__+0x3e385c8>
}
80007662:	0001                	nop
80007664:	8082                	ret

Disassembly of section .text.init_puart_pins:

80007666 <init_puart_pins>:

void init_puart_pins(void)
{
    HPM_PIOC->PAD[IOC_PAD_PY00].FUNC_CTL = PIOC_PY00_FUNC_CTL_PURT_TXD;
80007666:	f4118737          	lui	a4,0xf4118
8000766a:	6785                	lui	a5,0x1
8000766c:	97ba                	add	a5,a5,a4
8000766e:	4705                	li	a4,1
80007670:	e0e7a023          	sw	a4,-512(a5) # e00 <__NOR_CFG_OPTION_segment_size__+0x200>

    HPM_PIOC->PAD[IOC_PAD_PY01].FUNC_CTL = PIOC_PY01_FUNC_CTL_PURT_RXD;
80007674:	f4118737          	lui	a4,0xf4118
80007678:	6785                	lui	a5,0x1
8000767a:	97ba                	add	a5,a5,a4
8000767c:	4705                	li	a4,1
8000767e:	e0e7a423          	sw	a4,-504(a5) # e08 <__NOR_CFG_OPTION_segment_size__+0x208>
}
80007682:	0001                	nop
80007684:	8082                	ret

Disassembly of section .text.init_pwm1_pins:

80007686 <init_pwm1_pins>:
    HPM_IOC->PAD[IOC_PAD_PB05].FUNC_CTL = IOC_PB05_FUNC_CTL_TRGM_P_05;
}

void init_pwm1_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PE08].FUNC_CTL = IOC_PE08_FUNC_CTL_PWM1_P_0;
80007686:	f40407b7          	lui	a5,0xf4040
8000768a:	4741                	li	a4,16
8000768c:	44e7a023          	sw	a4,1088(a5) # f4040440 <__AHB_SRAM_segment_end__+0x3e38440>

    HPM_IOC->PAD[IOC_PAD_PE09].FUNC_CTL = IOC_PE09_FUNC_CTL_PWM1_P_1;
80007690:	f40407b7          	lui	a5,0xf4040
80007694:	4741                	li	a4,16
80007696:	44e7a423          	sw	a4,1096(a5) # f4040448 <__AHB_SRAM_segment_end__+0x3e38448>

    HPM_IOC->PAD[IOC_PAD_PE10].FUNC_CTL = IOC_PE10_FUNC_CTL_PWM1_P_2;
8000769a:	f40407b7          	lui	a5,0xf4040
8000769e:	4741                	li	a4,16
800076a0:	44e7a823          	sw	a4,1104(a5) # f4040450 <__AHB_SRAM_segment_end__+0x3e38450>

    HPM_IOC->PAD[IOC_PAD_PE11].FUNC_CTL = IOC_PE11_FUNC_CTL_PWM1_P_3;
800076a4:	f40407b7          	lui	a5,0xf4040
800076a8:	4741                	li	a4,16
800076aa:	44e7ac23          	sw	a4,1112(a5) # f4040458 <__AHB_SRAM_segment_end__+0x3e38458>

    HPM_IOC->PAD[IOC_PAD_PE12].FUNC_CTL = IOC_PE12_FUNC_CTL_PWM1_P_4;
800076ae:	f40407b7          	lui	a5,0xf4040
800076b2:	4741                	li	a4,16
800076b4:	46e7a023          	sw	a4,1120(a5) # f4040460 <__AHB_SRAM_segment_end__+0x3e38460>

    HPM_IOC->PAD[IOC_PAD_PE13].FUNC_CTL = IOC_PE13_FUNC_CTL_PWM1_P_5;
800076b8:	f40407b7          	lui	a5,0xf4040
800076bc:	4741                	li	a4,16
800076be:	46e7a423          	sw	a4,1128(a5) # f4040468 <__AHB_SRAM_segment_end__+0x3e38468>
}
800076c2:	0001                	nop
800076c4:	8082                	ret

Disassembly of section .text.init_qeiv2_qei0_ab_pins:

800076c6 <init_qeiv2_qei0_ab_pins>:
    HPM_IOC->PAD[IOC_PAD_PB05].FUNC_CTL = IOC_PB05_FUNC_CTL_QEI0_Z;
}

void init_qeiv2_qei0_ab_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PB07].FUNC_CTL = IOC_PB07_FUNC_CTL_QEI0_A;
800076c6:	f40407b7          	lui	a5,0xf4040
800076ca:	4751                	li	a4,20
800076cc:	12e7ac23          	sw	a4,312(a5) # f4040138 <__AHB_SRAM_segment_end__+0x3e38138>

    HPM_IOC->PAD[IOC_PAD_PB06].FUNC_CTL = IOC_PB06_FUNC_CTL_QEI0_B;
800076d0:	f40407b7          	lui	a5,0xf4040
800076d4:	4751                	li	a4,20
800076d6:	12e7a823          	sw	a4,304(a5) # f4040130 <__AHB_SRAM_segment_end__+0x3e38130>
}
800076da:	0001                	nop
800076dc:	8082                	ret

Disassembly of section .text.init_adc_bldc_pins:

800076de <init_adc_bldc_pins>:
}

void init_adc_bldc_pins(void)
{
    /* ADC_IU: ADC0.14 / ADC1.14 */
    HPM_IOC->PAD[IOC_PAD_PF06].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
800076de:	f40407b7          	lui	a5,0xf4040
800076e2:	10000713          	li	a4,256
800076e6:	52e7a823          	sw	a4,1328(a5) # f4040530 <__AHB_SRAM_segment_end__+0x3e38530>

    /* ADC_IV: ADC0.10 / ADC1.10 */
    HPM_IOC->PAD[IOC_PAD_PF08].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
800076ea:	f40407b7          	lui	a5,0xf4040
800076ee:	10000713          	li	a4,256
800076f2:	54e7a023          	sw	a4,1344(a5) # f4040540 <__AHB_SRAM_segment_end__+0x3e38540>

    /* ADC_IW: ADC2.11 / ADC3.11 */
    HPM_IOC->PAD[IOC_PAD_PF19].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
800076f6:	f40407b7          	lui	a5,0xf4040
800076fa:	10000713          	li	a4,256
800076fe:	58e7ac23          	sw	a4,1432(a5) # f4040598 <__AHB_SRAM_segment_end__+0x3e38598>

    /* ADC_A: ADC0.1 / ADC1.1 */
    HPM_IOC->PAD[IOC_PAD_PF10].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007702:	f40407b7          	lui	a5,0xf4040
80007706:	10000713          	li	a4,256
8000770a:	54e7a823          	sw	a4,1360(a5) # f4040550 <__AHB_SRAM_segment_end__+0x3e38550>

    /* ADC_B: ADC0.15 / ADC1.15 */
    HPM_IOC->PAD[IOC_PAD_PF07].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
8000770e:	f40407b7          	lui	a5,0xf4040
80007712:	10000713          	li	a4,256
80007716:	52e7ac23          	sw	a4,1336(a5) # f4040538 <__AHB_SRAM_segment_end__+0x3e38538>

    /* ADC_C: ADC2.00 / ADC3.00 */
    HPM_IOC->PAD[IOC_PAD_PF27].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
8000771a:	f40407b7          	lui	a5,0xf4040
8000771e:	10000713          	li	a4,256
80007722:	5ce7ac23          	sw	a4,1496(a5) # f40405d8 <__AHB_SRAM_segment_end__+0x3e385d8>

    /* ADC_D: ADC2.03 / ADC3.03 */
    HPM_IOC->PAD[IOC_PAD_PF20].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007726:	f40407b7          	lui	a5,0xf4040
8000772a:	10000713          	li	a4,256
8000772e:	5ae7a023          	sw	a4,1440(a5) # f40405a0 <__AHB_SRAM_segment_end__+0x3e385a0>
}
80007732:	0001                	nop
80007734:	8082                	ret

Disassembly of section .text.gptmr_check_status:

80007736 <gptmr_check_status>:
 *
 * @param [in] ptr GPTMR base address
 * @param [in] mask channel flag mask
 */
static inline bool gptmr_check_status(GPTMR_Type *ptr, uint32_t mask)
{
80007736:	1141                	addi	sp,sp,-16
80007738:	c62a                	sw	a0,12(sp)
8000773a:	c42e                	sw	a1,8(sp)
    return (ptr->SR & mask) == mask;
8000773c:	47b2                	lw	a5,12(sp)
8000773e:	2007a703          	lw	a4,512(a5)
80007742:	47a2                	lw	a5,8(sp)
80007744:	8ff9                	and	a5,a5,a4
80007746:	4722                	lw	a4,8(sp)
80007748:	40f707b3          	sub	a5,a4,a5
8000774c:	0017b793          	seqz	a5,a5
80007750:	0ff7f793          	zext.b	a5,a5
}
80007754:	853e                	mv	a0,a5
80007756:	0141                	addi	sp,sp,16
80007758:	8082                	ret

Disassembly of section .text.gptmr_clear_status:

8000775a <gptmr_clear_status>:
 *
 * @param [in] ptr GPTMR base address
 * @param [in] mask channel flag mask
 */
static inline void gptmr_clear_status(GPTMR_Type *ptr, uint32_t mask)
{
8000775a:	1141                	addi	sp,sp,-16
8000775c:	c62a                	sw	a0,12(sp)
8000775e:	c42e                	sw	a1,8(sp)
    ptr->SR = mask;
80007760:	47b2                	lw	a5,12(sp)
80007762:	4722                	lw	a4,8(sp)
80007764:	20e7a023          	sw	a4,512(a5)
}
80007768:	0001                	nop
8000776a:	0141                	addi	sp,sp,16
8000776c:	8082                	ret

Disassembly of section .text.board_init_console:

8000776e <board_init_console>:
{
8000776e:	1101                	addi	sp,sp,-32
80007770:	ce06                	sw	ra,28(sp)
    init_uart_pins((UART_Type *) BOARD_CONSOLE_UART_BASE);
80007772:	f0040537          	lui	a0,0xf0040
80007776:	2ee5                	jal	80007b6e <init_uart_pins>
    clock_add_to_group(BOARD_CONSOLE_UART_CLK_NAME, 0);
80007778:	4581                	li	a1,0
8000777a:	012107b7          	lui	a5,0x1210
8000777e:	02178513          	addi	a0,a5,33 # 1210021 <__AXI_SRAM_segment_used_end__+0xffb9>
80007782:	dbdfc0ef          	jal	8000453e <clock_add_to_group>
    cfg.type = BOARD_CONSOLE_TYPE;
80007786:	c002                	sw	zero,0(sp)
    cfg.base = (uint32_t) BOARD_CONSOLE_UART_BASE;
80007788:	f00407b7          	lui	a5,0xf0040
8000778c:	c23e                	sw	a5,4(sp)
    cfg.src_freq_in_hz = clock_get_frequency(BOARD_CONSOLE_UART_CLK_NAME);
8000778e:	012107b7          	lui	a5,0x1210
80007792:	02178513          	addi	a0,a5,33 # 1210021 <__AXI_SRAM_segment_used_end__+0xffb9>
80007796:	36b9                	jal	800072e4 <clock_get_frequency>
80007798:	87aa                	mv	a5,a0
8000779a:	c43e                	sw	a5,8(sp)
    cfg.baudrate = BOARD_CONSOLE_UART_BAUDRATE;
8000779c:	67f1                	lui	a5,0x1c
8000779e:	20078793          	addi	a5,a5,512 # 1c200 <__AHB_SRAM_segment_size__+0x14200>
800077a2:	c63e                	sw	a5,12(sp)
    if (status_success != console_init(&cfg)) {
800077a4:	878a                	mv	a5,sp
800077a6:	853e                	mv	a0,a5
800077a8:	720010ef          	jal	80008ec8 <console_init>
800077ac:	87aa                	mv	a5,a0
800077ae:	c391                	beqz	a5,800077b2 <.L48>

800077b0 <.L47>:
        while (1) {
800077b0:	a001                	j	800077b0 <.L47>

800077b2 <.L48>:
}
800077b2:	0001                	nop
800077b4:	40f2                	lw	ra,28(sp)
800077b6:	6105                	addi	sp,sp,32
800077b8:	8082                	ret

Disassembly of section .text.board_print_clock_freq:

800077ba <board_print_clock_freq>:
{
800077ba:	1141                	addi	sp,sp,-16
800077bc:	c606                	sw	ra,12(sp)
    printf("==============================\n");
800077be:	c6818513          	addi	a0,gp,-920 # 80003500 <.LC0>
800077c2:	ddefe0ef          	jal	80005da0 <printf>
    printf(" %s clock summary\n", BOARD_NAME);
800077c6:	c8818593          	addi	a1,gp,-888 # 80003520 <.LC1>
800077ca:	c9418513          	addi	a0,gp,-876 # 8000352c <.LC2>
800077ce:	dd2fe0ef          	jal	80005da0 <printf>
    printf("==============================\n");
800077d2:	c6818513          	addi	a0,gp,-920 # 80003500 <.LC0>
800077d6:	dcafe0ef          	jal	80005da0 <printf>
    printf("cpu0:\t\t %dHz\n", clock_get_frequency(clock_cpu0));
800077da:	4501                	li	a0,0
800077dc:	3621                	jal	800072e4 <clock_get_frequency>
800077de:	87aa                	mv	a5,a0
800077e0:	85be                	mv	a1,a5
800077e2:	ca818513          	addi	a0,gp,-856 # 80003540 <.LC3>
800077e6:	dbafe0ef          	jal	80005da0 <printf>
    printf("cpu1:\t\t %dHz\n", clock_get_frequency(clock_cpu1));
800077ea:	000807b7          	lui	a5,0x80
800077ee:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
800077f2:	3ccd                	jal	800072e4 <clock_get_frequency>
800077f4:	87aa                	mv	a5,a0
800077f6:	85be                	mv	a1,a5
800077f8:	cb818513          	addi	a0,gp,-840 # 80003550 <.LC4>
800077fc:	da4fe0ef          	jal	80005da0 <printf>
    printf("ahb:\t\t %luHz\n", clock_get_frequency(clock_ahb0));
80007800:	010007b7          	lui	a5,0x1000
80007804:	00478513          	addi	a0,a5,4 # 1000004 <_flash_size+0x4>
80007808:	3cf1                	jal	800072e4 <clock_get_frequency>
8000780a:	87aa                	mv	a5,a0
8000780c:	85be                	mv	a1,a5
8000780e:	cc818513          	addi	a0,gp,-824 # 80003560 <.LC5>
80007812:	d8efe0ef          	jal	80005da0 <printf>
    printf("axif:\t\t %dHz\n", clock_get_frequency(clock_axif));
80007816:	77c1                	lui	a5,0xffff0
80007818:	00578513          	addi	a0,a5,5 # ffff0005 <__AHB_SRAM_segment_end__+0xfde8005>
8000781c:	34e1                	jal	800072e4 <clock_get_frequency>
8000781e:	87aa                	mv	a5,a0
80007820:	85be                	mv	a1,a5
80007822:	cd818513          	addi	a0,gp,-808 # 80003570 <.LC6>
80007826:	d7afe0ef          	jal	80005da0 <printf>
    printf("axis:\t\t %dHz\n", clock_get_frequency(clock_axis));
8000782a:	010107b7          	lui	a5,0x1010
8000782e:	00678513          	addi	a0,a5,6 # 1010006 <_flash_size+0x10006>
80007832:	3c4d                	jal	800072e4 <clock_get_frequency>
80007834:	87aa                	mv	a5,a0
80007836:	85be                	mv	a1,a5
80007838:	ce818513          	addi	a0,gp,-792 # 80003580 <.LC7>
8000783c:	d64fe0ef          	jal	80005da0 <printf>
    printf("axic:\t\t %dHz\n", clock_get_frequency(clock_axic));
80007840:	010207b7          	lui	a5,0x1020
80007844:	00778513          	addi	a0,a5,7 # 1020007 <_flash_size+0x20007>
80007848:	3c71                	jal	800072e4 <clock_get_frequency>
8000784a:	87aa                	mv	a5,a0
8000784c:	85be                	mv	a1,a5
8000784e:	cf818513          	addi	a0,gp,-776 # 80003590 <.LC8>
80007852:	d4efe0ef          	jal	80005da0 <printf>
    printf("axin:\t\t %dHz\n", clock_get_frequency(clock_axin));
80007856:	010307b7          	lui	a5,0x1030
8000785a:	00878513          	addi	a0,a5,8 # 1030008 <_flash_size+0x30008>
8000785e:	3459                	jal	800072e4 <clock_get_frequency>
80007860:	87aa                	mv	a5,a0
80007862:	85be                	mv	a1,a5
80007864:	d0818513          	addi	a0,gp,-760 # 800035a0 <.LC9>
80007868:	d38fe0ef          	jal	80005da0 <printf>
    printf("xpi0:\t\t %dHz\n", clock_get_frequency(clock_xpi0));
8000786c:	016f07b7          	lui	a5,0x16f0
80007870:	03f78513          	addi	a0,a5,63 # 16f003f <__SHARE_RAM_segment_end__+0x3f003f>
80007874:	3c85                	jal	800072e4 <clock_get_frequency>
80007876:	87aa                	mv	a5,a0
80007878:	85be                	mv	a1,a5
8000787a:	d1818513          	addi	a0,gp,-744 # 800035b0 <.LC10>
8000787e:	d22fe0ef          	jal	80005da0 <printf>
    printf("femc:\t\t %luHz\n", clock_get_frequency(clock_femc));
80007882:	017007b7          	lui	a5,0x1700
80007886:	04078513          	addi	a0,a5,64 # 1700040 <__SHARE_RAM_segment_end__+0x400040>
8000788a:	3ca9                	jal	800072e4 <clock_get_frequency>
8000788c:	87aa                	mv	a5,a0
8000788e:	85be                	mv	a1,a5
80007890:	d2818513          	addi	a0,gp,-728 # 800035c0 <.LC11>
80007894:	d0cfe0ef          	jal	80005da0 <printf>
    printf("mchtmr0:\t %dHz\n", clock_get_frequency(clock_mchtmr0));
80007898:	010607b7          	lui	a5,0x1060
8000789c:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
800078a0:	3491                	jal	800072e4 <clock_get_frequency>
800078a2:	87aa                	mv	a5,a0
800078a4:	85be                	mv	a1,a5
800078a6:	d3818513          	addi	a0,gp,-712 # 800035d0 <.LC12>
800078aa:	cf6fe0ef          	jal	80005da0 <printf>
    printf("mchtmr1:\t %dHz\n", clock_get_frequency(clock_mchtmr1));
800078ae:	010807b7          	lui	a5,0x1080
800078b2:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
800078b6:	343d                	jal	800072e4 <clock_get_frequency>
800078b8:	87aa                	mv	a5,a0
800078ba:	85be                	mv	a1,a5
800078bc:	d4818513          	addi	a0,gp,-696 # 800035e0 <.LC13>
800078c0:	ce0fe0ef          	jal	80005da0 <printf>
    printf("==============================\n");
800078c4:	c6818513          	addi	a0,gp,-920 # 80003500 <.LC0>
800078c8:	cd8fe0ef          	jal	80005da0 <printf>
}
800078cc:	0001                	nop
800078ce:	40b2                	lw	ra,12(sp)
800078d0:	0141                	addi	sp,sp,16
800078d2:	8082                	ret

Disassembly of section .text.board_turnoff_rgb_led:

800078d4 <board_turnoff_rgb_led>:
{
800078d4:	1141                	addi	sp,sp,-16
    uint32_t pad_ctl = IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_PS_SET(BOARD_LED_OFF_LEVEL);
800078d6:	000207b7          	lui	a5,0x20
800078da:	c63e                	sw	a5,12(sp)
    HPM_IOC->PAD[IOC_PAD_PE14].FUNC_CTL = IOC_PE14_FUNC_CTL_GPIO_E_14;
800078dc:	f40407b7          	lui	a5,0xf4040
800078e0:	4607a823          	sw	zero,1136(a5) # f4040470 <__AHB_SRAM_segment_end__+0x3e38470>
    HPM_IOC->PAD[IOC_PAD_PE15].FUNC_CTL = IOC_PE15_FUNC_CTL_GPIO_E_15;
800078e4:	f40407b7          	lui	a5,0xf4040
800078e8:	4607ac23          	sw	zero,1144(a5) # f4040478 <__AHB_SRAM_segment_end__+0x3e38478>
    HPM_IOC->PAD[IOC_PAD_PE04].FUNC_CTL = IOC_PE04_FUNC_CTL_GPIO_E_04;
800078ec:	f40407b7          	lui	a5,0xf4040
800078f0:	4207a023          	sw	zero,1056(a5) # f4040420 <__AHB_SRAM_segment_end__+0x3e38420>
    HPM_IOC->PAD[IOC_PAD_PE14].PAD_CTL = pad_ctl;
800078f4:	f40407b7          	lui	a5,0xf4040
800078f8:	4732                	lw	a4,12(sp)
800078fa:	46e7aa23          	sw	a4,1140(a5) # f4040474 <__AHB_SRAM_segment_end__+0x3e38474>
    HPM_IOC->PAD[IOC_PAD_PE15].PAD_CTL = pad_ctl;
800078fe:	f40407b7          	lui	a5,0xf4040
80007902:	4732                	lw	a4,12(sp)
80007904:	46e7ae23          	sw	a4,1148(a5) # f404047c <__AHB_SRAM_segment_end__+0x3e3847c>
    HPM_IOC->PAD[IOC_PAD_PE04].PAD_CTL = pad_ctl;
80007908:	f40407b7          	lui	a5,0xf4040
8000790c:	4732                	lw	a4,12(sp)
8000790e:	42e7a223          	sw	a4,1060(a5) # f4040424 <__AHB_SRAM_segment_end__+0x3e38424>
}
80007912:	0001                	nop
80007914:	0141                	addi	sp,sp,16
80007916:	8082                	ret

Disassembly of section .text.board_init:

80007918 <board_init>:
{
80007918:	1141                	addi	sp,sp,-16
8000791a:	c606                	sw	ra,12(sp)
    board_turnoff_rgb_led();
8000791c:	3f65                	jal	800078d4 <board_turnoff_rgb_led>
    board_init_clock();
8000791e:	e19fc0ef          	jal	80004736 <board_init_clock>
    board_init_console();
80007922:	35b1                	jal	8000776e <board_init_console>
    board_init_pmp();
80007924:	2015                	jal	80007948 <board_init_pmp>
    board_print_clock_freq();
80007926:	3d51                	jal	800077ba <board_print_clock_freq>
    board_print_banner();
80007928:	dd9fc0ef          	jal	80004700 <board_print_banner>
}
8000792c:	0001                	nop
8000792e:	40b2                	lw	ra,12(sp)
80007930:	0141                	addi	sp,sp,16
80007932:	8082                	ret

Disassembly of section .text.board_delay_ms:

80007934 <board_delay_ms>:
{
80007934:	1101                	addi	sp,sp,-32
80007936:	ce06                	sw	ra,28(sp)
80007938:	c62a                	sw	a0,12(sp)
    clock_cpu_delay_ms(ms);
8000793a:	4532                	lw	a0,12(sp)
8000793c:	c3dfc0ef          	jal	80004578 <clock_cpu_delay_ms>
}
80007940:	0001                	nop
80007942:	40f2                	lw	ra,28(sp)
80007944:	6105                	addi	sp,sp,32
80007946:	8082                	ret

Disassembly of section .text.board_init_pmp:

80007948 <board_init_pmp>:
{
80007948:	712d                	addi	sp,sp,-288
8000794a:	10112e23          	sw	ra,284(sp)
    pmp_entry_t pmp_entry[16] = {0};
8000794e:	878a                	mv	a5,sp
80007950:	10000713          	li	a4,256
80007954:	863a                	mv	a2,a4
80007956:	4581                	li	a1,0
80007958:	853e                	mv	a0,a5
8000795a:	2ba020ef          	jal	80009c14 <memset>
    uint8_t index = 0;
8000795e:	100107a3          	sb	zero,271(sp)
    pmp_entry[index].pmp_addr = 0xFFFFFFFF;
80007962:	10f14783          	lbu	a5,271(sp)
80007966:	0792                	slli	a5,a5,0x4
80007968:	11078793          	addi	a5,a5,272
8000796c:	978a                	add	a5,a5,sp
8000796e:	577d                	li	a4,-1
80007970:	eee7aa23          	sw	a4,-268(a5)
    pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
80007974:	10f14783          	lbu	a5,271(sp)
80007978:	0792                	slli	a5,a5,0x4
8000797a:	11078793          	addi	a5,a5,272
8000797e:	978a                	add	a5,a5,sp
80007980:	477d                	li	a4,31
80007982:	eee78823          	sb	a4,-272(a5)
    index++;
80007986:	10f14783          	lbu	a5,271(sp)
8000798a:	0785                	addi	a5,a5,1
8000798c:	10f107a3          	sb	a5,271(sp)
    start_addr = (uint32_t) __noncacheable_start__;
80007990:	012807b7          	lui	a5,0x1280
80007994:	00078793          	mv	a5,a5
80007998:	10f12423          	sw	a5,264(sp)
    end_addr = (uint32_t) __noncacheable_end__;
8000799c:	012c07b7          	lui	a5,0x12c0
800079a0:	00078793          	mv	a5,a5
800079a4:	10f12223          	sw	a5,260(sp)
    length = end_addr - start_addr;
800079a8:	10412703          	lw	a4,260(sp)
800079ac:	10812783          	lw	a5,264(sp)
800079b0:	40f707b3          	sub	a5,a4,a5
800079b4:	10f12023          	sw	a5,256(sp)
    if (length > 0) {
800079b8:	10012783          	lw	a5,256(sp)
800079bc:	cfc5                	beqz	a5,80007a74 <.L127>
        assert((length & (length - 1U)) == 0U);
800079be:	10012783          	lw	a5,256(sp)
800079c2:	fff78713          	addi	a4,a5,-1 # 12bffff <__AXI_SRAM_segment_end__+0x3ffff>
800079c6:	10012783          	lw	a5,256(sp)
800079ca:	8ff9                	and	a5,a5,a4
800079cc:	cb89                	beqz	a5,800079de <.L128>
800079ce:	20500613          	li	a2,517
800079d2:	06818593          	addi	a1,gp,104 # 80003900 <.LC21>
800079d6:	0a418513          	addi	a0,gp,164 # 8000393c <.LC22>
800079da:	d29fd0ef          	jal	80005702 <__SEGGER_RTL_X_assert>

800079de <.L128>:
        assert((start_addr & (length - 1U)) == 0U);
800079de:	10012783          	lw	a5,256(sp)
800079e2:	fff78713          	addi	a4,a5,-1
800079e6:	10812783          	lw	a5,264(sp)
800079ea:	8ff9                	and	a5,a5,a4
800079ec:	cb89                	beqz	a5,800079fe <.L129>
800079ee:	20600613          	li	a2,518
800079f2:	06818593          	addi	a1,gp,104 # 80003900 <.LC21>
800079f6:	0c418513          	addi	a0,gp,196 # 8000395c <.LC23>
800079fa:	d09fd0ef          	jal	80005702 <__SEGGER_RTL_X_assert>

800079fe <.L129>:
        pmp_entry[index].pmp_addr = PMP_NAPOT_ADDR(start_addr, length);
800079fe:	10012783          	lw	a5,256(sp)
80007a02:	0017d713          	srli	a4,a5,0x1
80007a06:	10812783          	lw	a5,264(sp)
80007a0a:	97ba                	add	a5,a5,a4
80007a0c:	fff78713          	addi	a4,a5,-1
80007a10:	10f14783          	lbu	a5,271(sp)
80007a14:	8309                	srli	a4,a4,0x2
80007a16:	0792                	slli	a5,a5,0x4
80007a18:	11078793          	addi	a5,a5,272
80007a1c:	978a                	add	a5,a5,sp
80007a1e:	eee7aa23          	sw	a4,-268(a5)
        pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
80007a22:	10f14783          	lbu	a5,271(sp)
80007a26:	0792                	slli	a5,a5,0x4
80007a28:	11078793          	addi	a5,a5,272
80007a2c:	978a                	add	a5,a5,sp
80007a2e:	477d                	li	a4,31
80007a30:	eee78823          	sb	a4,-272(a5)
        pmp_entry[index].pma_addr = PMA_NAPOT_ADDR(start_addr, length);
80007a34:	10012783          	lw	a5,256(sp)
80007a38:	0017d713          	srli	a4,a5,0x1
80007a3c:	10812783          	lw	a5,264(sp)
80007a40:	97ba                	add	a5,a5,a4
80007a42:	fff78713          	addi	a4,a5,-1
80007a46:	10f14783          	lbu	a5,271(sp)
80007a4a:	8309                	srli	a4,a4,0x2
80007a4c:	0792                	slli	a5,a5,0x4
80007a4e:	11078793          	addi	a5,a5,272
80007a52:	978a                	add	a5,a5,sp
80007a54:	eee7ae23          	sw	a4,-260(a5)
        pmp_entry[index].pma_cfg.val = PMA_CFG(ADDR_MATCH_NAPOT, MEM_TYPE_MEM_NON_CACHE_BUF, AMO_EN);
80007a58:	10f14783          	lbu	a5,271(sp)
80007a5c:	0792                	slli	a5,a5,0x4
80007a5e:	11078793          	addi	a5,a5,272
80007a62:	978a                	add	a5,a5,sp
80007a64:	473d                	li	a4,15
80007a66:	eee78c23          	sb	a4,-264(a5)
        index++;
80007a6a:	10f14783          	lbu	a5,271(sp)
80007a6e:	0785                	addi	a5,a5,1
80007a70:	10f107a3          	sb	a5,271(sp)

80007a74 <.L127>:
    start_addr = (uint32_t)__share_mem_start__;
80007a74:	012fc7b7          	lui	a5,0x12fc
80007a78:	00078793          	mv	a5,a5
80007a7c:	10f12423          	sw	a5,264(sp)
    end_addr = (uint32_t)__share_mem_end__;
80007a80:	013007b7          	lui	a5,0x1300
80007a84:	00078793          	mv	a5,a5
80007a88:	10f12223          	sw	a5,260(sp)
    length = end_addr - start_addr;
80007a8c:	10412703          	lw	a4,260(sp)
80007a90:	10812783          	lw	a5,264(sp)
80007a94:	40f707b3          	sub	a5,a4,a5
80007a98:	10f12023          	sw	a5,256(sp)
    if (length > 0) {
80007a9c:	10012783          	lw	a5,256(sp)
80007aa0:	cfc5                	beqz	a5,80007b58 <.L130>
        assert((length & (length - 1U)) == 0U);
80007aa2:	10012783          	lw	a5,256(sp)
80007aa6:	fff78713          	addi	a4,a5,-1 # 12fffff <__SHARE_RAM_segment_start__+0x3fff>
80007aaa:	10012783          	lw	a5,256(sp)
80007aae:	8ff9                	and	a5,a5,a4
80007ab0:	cb89                	beqz	a5,80007ac2 <.L131>
80007ab2:	21600613          	li	a2,534
80007ab6:	06818593          	addi	a1,gp,104 # 80003900 <.LC21>
80007aba:	0a418513          	addi	a0,gp,164 # 8000393c <.LC22>
80007abe:	c45fd0ef          	jal	80005702 <__SEGGER_RTL_X_assert>

80007ac2 <.L131>:
        assert((start_addr & (length - 1U)) == 0U);
80007ac2:	10012783          	lw	a5,256(sp)
80007ac6:	fff78713          	addi	a4,a5,-1
80007aca:	10812783          	lw	a5,264(sp)
80007ace:	8ff9                	and	a5,a5,a4
80007ad0:	cb89                	beqz	a5,80007ae2 <.L132>
80007ad2:	21700613          	li	a2,535
80007ad6:	06818593          	addi	a1,gp,104 # 80003900 <.LC21>
80007ada:	0c418513          	addi	a0,gp,196 # 8000395c <.LC23>
80007ade:	c25fd0ef          	jal	80005702 <__SEGGER_RTL_X_assert>

80007ae2 <.L132>:
        pmp_entry[index].pmp_addr = PMP_NAPOT_ADDR(start_addr, length);
80007ae2:	10012783          	lw	a5,256(sp)
80007ae6:	0017d713          	srli	a4,a5,0x1
80007aea:	10812783          	lw	a5,264(sp)
80007aee:	97ba                	add	a5,a5,a4
80007af0:	fff78713          	addi	a4,a5,-1
80007af4:	10f14783          	lbu	a5,271(sp)
80007af8:	8309                	srli	a4,a4,0x2
80007afa:	0792                	slli	a5,a5,0x4
80007afc:	11078793          	addi	a5,a5,272
80007b00:	978a                	add	a5,a5,sp
80007b02:	eee7aa23          	sw	a4,-268(a5)
        pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
80007b06:	10f14783          	lbu	a5,271(sp)
80007b0a:	0792                	slli	a5,a5,0x4
80007b0c:	11078793          	addi	a5,a5,272
80007b10:	978a                	add	a5,a5,sp
80007b12:	477d                	li	a4,31
80007b14:	eee78823          	sb	a4,-272(a5)
        pmp_entry[index].pma_addr = PMA_NAPOT_ADDR(start_addr, length);
80007b18:	10012783          	lw	a5,256(sp)
80007b1c:	0017d713          	srli	a4,a5,0x1
80007b20:	10812783          	lw	a5,264(sp)
80007b24:	97ba                	add	a5,a5,a4
80007b26:	fff78713          	addi	a4,a5,-1
80007b2a:	10f14783          	lbu	a5,271(sp)
80007b2e:	8309                	srli	a4,a4,0x2
80007b30:	0792                	slli	a5,a5,0x4
80007b32:	11078793          	addi	a5,a5,272
80007b36:	978a                	add	a5,a5,sp
80007b38:	eee7ae23          	sw	a4,-260(a5)
        pmp_entry[index].pma_cfg.val = PMA_CFG(ADDR_MATCH_NAPOT, MEM_TYPE_MEM_NON_CACHE_BUF, AMO_EN);
80007b3c:	10f14783          	lbu	a5,271(sp)
80007b40:	0792                	slli	a5,a5,0x4
80007b42:	11078793          	addi	a5,a5,272
80007b46:	978a                	add	a5,a5,sp
80007b48:	473d                	li	a4,15
80007b4a:	eee78c23          	sb	a4,-264(a5)
        index++;
80007b4e:	10f14783          	lbu	a5,271(sp)
80007b52:	0785                	addi	a5,a5,1
80007b54:	10f107a3          	sb	a5,271(sp)

80007b58 <.L130>:
    pmp_config(&pmp_entry[0], index);
80007b58:	10f14703          	lbu	a4,271(sp)
80007b5c:	878a                	mv	a5,sp
80007b5e:	85ba                	mv	a1,a4
80007b60:	853e                	mv	a0,a5
80007b62:	2b89                	jal	800080b4 <pmp_config>
}
80007b64:	0001                	nop
80007b66:	11c12083          	lw	ra,284(sp)
80007b6a:	6115                	addi	sp,sp,288
80007b6c:	8082                	ret

Disassembly of section .text.init_uart_pins:

80007b6e <init_uart_pins>:
    }
}
#endif

void init_uart_pins(UART_Type *ptr)
{
80007b6e:	1101                	addi	sp,sp,-32
80007b70:	ce06                	sw	ra,28(sp)
80007b72:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_UART0) {
80007b74:	4732                	lw	a4,12(sp)
80007b76:	f00407b7          	lui	a5,0xf0040
80007b7a:	00f71463          	bne	a4,a5,80007b82 <.L252>
        init_uart0_pins();
80007b7e:	3441                	jal	800075fe <init_uart0_pins>
    } else if (ptr == HPM_PUART) {
        init_puart_pins();
    } else {
        ;
    }
}
80007b80:	a02d                	j	80007baa <.L256>

80007b82 <.L252>:
    } else if (ptr == HPM_UART1) {
80007b82:	4732                	lw	a4,12(sp)
80007b84:	f00447b7          	lui	a5,0xf0044
80007b88:	00f71463          	bne	a4,a5,80007b90 <.L254>
        init_uart1_pins();
80007b8c:	3459                	jal	80007612 <init_uart1_pins>
}
80007b8e:	a831                	j	80007baa <.L256>

80007b90 <.L254>:
    } else if (ptr == HPM_UART14) {
80007b90:	4732                	lw	a4,12(sp)
80007b92:	f01987b7          	lui	a5,0xf0198
80007b96:	00f71463          	bne	a4,a5,80007b9e <.L255>
        init_uart14_pins();
80007b9a:	3c55                	jal	8000764e <init_uart14_pins>
}
80007b9c:	a039                	j	80007baa <.L256>

80007b9e <.L255>:
    } else if (ptr == HPM_PUART) {
80007b9e:	4732                	lw	a4,12(sp)
80007ba0:	f41247b7          	lui	a5,0xf4124
80007ba4:	00f71363          	bne	a4,a5,80007baa <.L256>
        init_puart_pins();
80007ba8:	3c7d                	jal	80007666 <init_puart_pins>

80007baa <.L256>:
}
80007baa:	0001                	nop
80007bac:	40f2                	lw	ra,28(sp)
80007bae:	6105                	addi	sp,sp,32
80007bb0:	8082                	ret

Disassembly of section .text.init_qei_trgm_pins:

80007bb2 <init_qei_trgm_pins>:
{
    init_qeiv2_uvw_pins(BOARD_BLDC_QEIV2_BASE);
}

void init_qei_trgm_pins(void)
{
80007bb2:	1141                	addi	sp,sp,-16
80007bb4:	c606                	sw	ra,12(sp)
    init_qeiv2_ab_pins(BOARD_BLDC_QEIV2_BASE);
80007bb6:	f0400537          	lui	a0,0xf0400
80007bba:	2015                	jal	80007bde <init_qeiv2_ab_pins>
}
80007bbc:	0001                	nop
80007bbe:	40b2                	lw	ra,12(sp)
80007bc0:	0141                	addi	sp,sp,16
80007bc2:	8082                	ret

Disassembly of section .text.init_pwm_pins:

80007bc4 <init_pwm_pins>:

void init_pwm_pins(PWMV2_Type *ptr)
{
80007bc4:	1101                	addi	sp,sp,-32
80007bc6:	ce06                	sw	ra,28(sp)
80007bc8:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_PWM1) {
80007bca:	4732                	lw	a4,12(sp)
80007bcc:	f04247b7          	lui	a5,0xf0424
80007bd0:	00f71363          	bne	a4,a5,80007bd6 <.L278>
        init_pwm1_pins();
80007bd4:	3c4d                	jal	80007686 <init_pwm1_pins>

80007bd6 <.L278>:
    } else {
        ;
    }
}
80007bd6:	0001                	nop
80007bd8:	40f2                	lw	ra,28(sp)
80007bda:	6105                	addi	sp,sp,32
80007bdc:	8082                	ret

Disassembly of section .text.init_qeiv2_ab_pins:

80007bde <init_qeiv2_ab_pins>:
        init_qeiv2_qei0_uvw_pins();
    }
}

void init_qeiv2_ab_pins(QEIV2_Type *ptr)
{
80007bde:	1101                	addi	sp,sp,-32
80007be0:	ce06                	sw	ra,28(sp)
80007be2:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_QEI0) {
80007be4:	4732                	lw	a4,12(sp)
80007be6:	f04007b7          	lui	a5,0xf0400
80007bea:	00f71363          	bne	a4,a5,80007bf0 <.L296>
        init_qeiv2_qei0_ab_pins();
80007bee:	3ce1                	jal	800076c6 <init_qeiv2_qei0_ab_pins>

80007bf0 <.L296>:
    }
}
80007bf0:	0001                	nop
80007bf2:	40f2                	lw	ra,28(sp)
80007bf4:	6105                	addi	sp,sp,32
80007bf6:	8082                	ret

Disassembly of section .text.uart_modem_config:

80007bf8 <uart_modem_config>:
 *
 * @param [in] ptr UART base address
 * @param config Pointer to modem config struct
 */
static inline void uart_modem_config(UART_Type *ptr, uart_modem_config_t *config)
{
80007bf8:	1141                	addi	sp,sp,-16
80007bfa:	c62a                	sw	a0,12(sp)
80007bfc:	c42e                	sw	a1,8(sp)
    ptr->MCR = UART_MCR_AFE_SET(config->auto_flow_ctrl_en)
80007bfe:	47a2                	lw	a5,8(sp)
80007c00:	0007c783          	lbu	a5,0(a5) # f0400000 <__AHB_SRAM_segment_end__+0x1f8000>
80007c04:	0796                	slli	a5,a5,0x5
80007c06:	0207f713          	andi	a4,a5,32
        | UART_MCR_LOOP_SET(config->loop_back_en)
80007c0a:	47a2                	lw	a5,8(sp)
80007c0c:	0017c783          	lbu	a5,1(a5)
80007c10:	0792                	slli	a5,a5,0x4
80007c12:	8bc1                	andi	a5,a5,16
80007c14:	8f5d                	or	a4,a4,a5
        | UART_MCR_RTS_SET(!config->set_rts_high);
80007c16:	47a2                	lw	a5,8(sp)
80007c18:	0027c783          	lbu	a5,2(a5)
80007c1c:	0017c793          	xori	a5,a5,1
80007c20:	0ff7f793          	zext.b	a5,a5
80007c24:	0786                	slli	a5,a5,0x1
80007c26:	8b89                	andi	a5,a5,2
80007c28:	8f5d                	or	a4,a4,a5
    ptr->MCR = UART_MCR_AFE_SET(config->auto_flow_ctrl_en)
80007c2a:	47b2                	lw	a5,12(sp)
80007c2c:	db98                	sw	a4,48(a5)
}
80007c2e:	0001                	nop
80007c30:	0141                	addi	sp,sp,16
80007c32:	8082                	ret

Disassembly of section .text.uart_disable_irq:

80007c34 <uart_disable_irq>:
 *
 * @param [in] ptr UART base address
 * @param irq_mask IRQ mask value to be disabled
 */
static inline void uart_disable_irq(UART_Type *ptr, uint32_t irq_mask)
{
80007c34:	1141                	addi	sp,sp,-16
80007c36:	c62a                	sw	a0,12(sp)
80007c38:	c42e                	sw	a1,8(sp)
    ptr->IER &= ~irq_mask;
80007c3a:	47b2                	lw	a5,12(sp)
80007c3c:	53d8                	lw	a4,36(a5)
80007c3e:	47a2                	lw	a5,8(sp)
80007c40:	fff7c793          	not	a5,a5
80007c44:	8f7d                	and	a4,a4,a5
80007c46:	47b2                	lw	a5,12(sp)
80007c48:	d3d8                	sw	a4,36(a5)
}
80007c4a:	0001                	nop
80007c4c:	0141                	addi	sp,sp,16
80007c4e:	8082                	ret

Disassembly of section .text.uart_enable_irq:

80007c50 <uart_enable_irq>:
 *
 * @param [in] ptr UART base address
 * @param irq_mask IRQ mask value to be enabled
 */
static inline void uart_enable_irq(UART_Type *ptr, uint32_t irq_mask)
{
80007c50:	1141                	addi	sp,sp,-16
80007c52:	c62a                	sw	a0,12(sp)
80007c54:	c42e                	sw	a1,8(sp)
    ptr->IER |= irq_mask;
80007c56:	47b2                	lw	a5,12(sp)
80007c58:	53d8                	lw	a4,36(a5)
80007c5a:	47a2                	lw	a5,8(sp)
80007c5c:	8f5d                	or	a4,a4,a5
80007c5e:	47b2                	lw	a5,12(sp)
80007c60:	d3d8                	sw	a4,36(a5)
}
80007c62:	0001                	nop
80007c64:	0141                	addi	sp,sp,16
80007c66:	8082                	ret

Disassembly of section .text.uart_default_config:

80007c68 <uart_default_config>:
{
80007c68:	1141                	addi	sp,sp,-16
80007c6a:	c62a                	sw	a0,12(sp)
80007c6c:	c42e                	sw	a1,8(sp)
    config->baudrate = 115200;
80007c6e:	47a2                	lw	a5,8(sp)
80007c70:	6771                	lui	a4,0x1c
80007c72:	20070713          	addi	a4,a4,512 # 1c200 <__AHB_SRAM_segment_size__+0x14200>
80007c76:	c3d8                	sw	a4,4(a5)
    config->word_length = word_length_8_bits;
80007c78:	47a2                	lw	a5,8(sp)
80007c7a:	470d                	li	a4,3
80007c7c:	00e784a3          	sb	a4,9(a5)
    config->parity = parity_none;
80007c80:	47a2                	lw	a5,8(sp)
80007c82:	00078523          	sb	zero,10(a5)
    config->num_of_stop_bits = stop_bits_1;
80007c86:	47a2                	lw	a5,8(sp)
80007c88:	00078423          	sb	zero,8(a5)
    config->fifo_enable = true;
80007c8c:	47a2                	lw	a5,8(sp)
80007c8e:	4705                	li	a4,1
80007c90:	00e78723          	sb	a4,14(a5)
    config->rx_fifo_level = uart_rx_fifo_trg_not_empty;
80007c94:	47a2                	lw	a5,8(sp)
80007c96:	00078623          	sb	zero,12(a5)
    config->tx_fifo_level = uart_tx_fifo_trg_not_full;
80007c9a:	47a2                	lw	a5,8(sp)
80007c9c:	477d                	li	a4,31
80007c9e:	00e785a3          	sb	a4,11(a5)
    config->dma_enable = false;
80007ca2:	47a2                	lw	a5,8(sp)
80007ca4:	000786a3          	sb	zero,13(a5)
    config->modem_config.auto_flow_ctrl_en = false;
80007ca8:	47a2                	lw	a5,8(sp)
80007caa:	000787a3          	sb	zero,15(a5)
    config->modem_config.loop_back_en = false;
80007cae:	47a2                	lw	a5,8(sp)
80007cb0:	00078823          	sb	zero,16(a5)
    config->modem_config.set_rts_high = false;
80007cb4:	47a2                	lw	a5,8(sp)
80007cb6:	000788a3          	sb	zero,17(a5)
    config->rxidle_config.detect_enable = false;
80007cba:	47a2                	lw	a5,8(sp)
80007cbc:	00078923          	sb	zero,18(a5)
    config->rxidle_config.detect_irq_enable = false;
80007cc0:	47a2                	lw	a5,8(sp)
80007cc2:	000789a3          	sb	zero,19(a5)
    config->rxidle_config.idle_cond = uart_rxline_idle_cond_rxline_logic_one;
80007cc6:	47a2                	lw	a5,8(sp)
80007cc8:	00078a23          	sb	zero,20(a5)
    config->rxidle_config.threshold = 10; /* 10-bit for typical UART configuration (8-N-1) */
80007ccc:	47a2                	lw	a5,8(sp)
80007cce:	4729                	li	a4,10
80007cd0:	00e78aa3          	sb	a4,21(a5)
    config->txidle_config.detect_enable = false;
80007cd4:	47a2                	lw	a5,8(sp)
80007cd6:	00078b23          	sb	zero,22(a5)
    config->txidle_config.detect_irq_enable = false;
80007cda:	47a2                	lw	a5,8(sp)
80007cdc:	00078ba3          	sb	zero,23(a5)
    config->txidle_config.idle_cond = uart_rxline_idle_cond_rxline_logic_one;
80007ce0:	47a2                	lw	a5,8(sp)
80007ce2:	00078c23          	sb	zero,24(a5)
    config->txidle_config.threshold = 10; /* 10-bit for typical UART configuration (8-N-1) */
80007ce6:	47a2                	lw	a5,8(sp)
80007ce8:	4729                	li	a4,10
80007cea:	00e78ca3          	sb	a4,25(a5)
    config->rx_enable = true;
80007cee:	47a2                	lw	a5,8(sp)
80007cf0:	4705                	li	a4,1
80007cf2:	00e78d23          	sb	a4,26(a5)
}
80007cf6:	0001                	nop
80007cf8:	0141                	addi	sp,sp,16
80007cfa:	8082                	ret

Disassembly of section .text.uart_calculate_baudrate:

80007cfc <uart_calculate_baudrate>:
{
80007cfc:	711d                	addi	sp,sp,-96
80007cfe:	ce86                	sw	ra,92(sp)
80007d00:	cca2                	sw	s0,88(sp)
80007d02:	caa6                	sw	s1,84(sp)
80007d04:	c8ca                	sw	s2,80(sp)
80007d06:	c6ce                	sw	s3,76(sp)
80007d08:	c4d2                	sw	s4,72(sp)
80007d0a:	c2d6                	sw	s5,68(sp)
80007d0c:	c0da                	sw	s6,64(sp)
80007d0e:	de5e                	sw	s7,60(sp)
80007d10:	dc62                	sw	s8,56(sp)
80007d12:	da66                	sw	s9,52(sp)
80007d14:	c62a                	sw	a0,12(sp)
80007d16:	c42e                	sw	a1,8(sp)
80007d18:	c232                	sw	a2,4(sp)
80007d1a:	c036                	sw	a3,0(sp)
    if ((div_out == NULL) || (!freq) || (!baudrate)
80007d1c:	4692                	lw	a3,4(sp)
80007d1e:	ca9d                	beqz	a3,80007d54 <.L6>
80007d20:	46b2                	lw	a3,12(sp)
80007d22:	ca8d                	beqz	a3,80007d54 <.L6>
80007d24:	46a2                	lw	a3,8(sp)
80007d26:	c69d                	beqz	a3,80007d54 <.L6>
            || (baudrate < HPM_UART_MINIMUM_BAUDRATE)
80007d28:	4622                	lw	a2,8(sp)
80007d2a:	0c700693          	li	a3,199
80007d2e:	02c6f363          	bgeu	a3,a2,80007d54 <.L6>
            || (freq / HPM_UART_BAUDRATE_DIV_MIN < baudrate * HPM_UART_OSC_MIN)
80007d32:	46a2                	lw	a3,8(sp)
80007d34:	068e                	slli	a3,a3,0x3
80007d36:	4632                	lw	a2,12(sp)
80007d38:	00d66e63          	bltu	a2,a3,80007d54 <.L6>
            || (freq / HPM_UART_BAUDRATE_DIV_MAX > (baudrate * HPM_UART_OSC_MAX))) {
80007d3c:	4632                	lw	a2,12(sp)
80007d3e:	800086b7          	lui	a3,0x80008
80007d42:	0685                	addi	a3,a3,1 # 80008001 <write_pmp_cfg+0x5>
80007d44:	02d636b3          	mulhu	a3,a2,a3
80007d48:	00f6d613          	srli	a2,a3,0xf
80007d4c:	46a2                	lw	a3,8(sp)
80007d4e:	0696                	slli	a3,a3,0x5
80007d50:	00c6f463          	bgeu	a3,a2,80007d58 <.L7>

80007d54 <.L6>:
        return 0;
80007d54:	4781                	li	a5,0
80007d56:	a2fd                	j	80007f44 <.L8>

80007d58 <.L7>:
    tmp = ((uint64_t)freq * HPM_UART_BAUDRATE_SCALE) / baudrate;
80007d58:	46b2                	lw	a3,12(sp)
80007d5a:	8736                	mv	a4,a3
80007d5c:	4781                	li	a5,0
80007d5e:	3e800693          	li	a3,1000
80007d62:	02d78633          	mul	a2,a5,a3
80007d66:	4681                	li	a3,0
80007d68:	02d706b3          	mul	a3,a4,a3
80007d6c:	9636                	add	a2,a2,a3
80007d6e:	3e800693          	li	a3,1000
80007d72:	02d705b3          	mul	a1,a4,a3
80007d76:	02d738b3          	mulhu	a7,a4,a3
80007d7a:	882e                	mv	a6,a1
80007d7c:	011607b3          	add	a5,a2,a7
80007d80:	88be                	mv	a7,a5
80007d82:	47a2                	lw	a5,8(sp)
80007d84:	833e                	mv	t1,a5
80007d86:	4381                	li	t2,0
80007d88:	861a                	mv	a2,t1
80007d8a:	869e                	mv	a3,t2
80007d8c:	8542                	mv	a0,a6
80007d8e:	85c6                	mv	a1,a7
80007d90:	598010ef          	jal	80009328 <__udivdi3>
80007d94:	872a                	mv	a4,a0
80007d96:	87ae                	mv	a5,a1
80007d98:	d03a                	sw	a4,32(sp)
80007d9a:	d23e                	sw	a5,36(sp)
    for (osc = HPM_UART_OSC_MIN; osc <= UART_SOC_OVERSAMPLE_MAX; osc += 2) {
80007d9c:	47a1                	li	a5,8
80007d9e:	d63e                	sw	a5,44(sp)
80007da0:	aa61                	j	80007f38 <.L9>

80007da2 <.L21>:
        delta = 0;
80007da2:	d402                	sw	zero,40(sp)
        div = (uint32_t)((tmp + osc * (HPM_UART_BAUDRATE_SCALE / 2)) / (osc * HPM_UART_BAUDRATE_SCALE));
80007da4:	5732                	lw	a4,44(sp)
80007da6:	87ba                	mv	a5,a4
80007da8:	078a                	slli	a5,a5,0x2
80007daa:	97ba                	add	a5,a5,a4
80007dac:	00279713          	slli	a4,a5,0x2
80007db0:	97ba                	add	a5,a5,a4
80007db2:	00279713          	slli	a4,a5,0x2
80007db6:	97ba                	add	a5,a5,a4
80007db8:	078a                	slli	a5,a5,0x2
80007dba:	843e                	mv	s0,a5
80007dbc:	4481                	li	s1,0
80007dbe:	5602                	lw	a2,32(sp)
80007dc0:	5692                	lw	a3,36(sp)
80007dc2:	00c40733          	add	a4,s0,a2
80007dc6:	85ba                	mv	a1,a4
80007dc8:	0085b5b3          	sltu	a1,a1,s0
80007dcc:	00d487b3          	add	a5,s1,a3
80007dd0:	00f586b3          	add	a3,a1,a5
80007dd4:	87b6                	mv	a5,a3
80007dd6:	853a                	mv	a0,a4
80007dd8:	85be                	mv	a1,a5
80007dda:	5732                	lw	a4,44(sp)
80007ddc:	87ba                	mv	a5,a4
80007dde:	078a                	slli	a5,a5,0x2
80007de0:	97ba                	add	a5,a5,a4
80007de2:	00279713          	slli	a4,a5,0x2
80007de6:	97ba                	add	a5,a5,a4
80007de8:	00279713          	slli	a4,a5,0x2
80007dec:	97ba                	add	a5,a5,a4
80007dee:	078e                	slli	a5,a5,0x3
80007df0:	8b3e                	mv	s6,a5
80007df2:	4b81                	li	s7,0
80007df4:	865a                	mv	a2,s6
80007df6:	86de                	mv	a3,s7
80007df8:	530010ef          	jal	80009328 <__udivdi3>
80007dfc:	872a                	mv	a4,a0
80007dfe:	87ae                	mv	a5,a1
80007e00:	ce3a                	sw	a4,28(sp)
        if (div < HPM_UART_BAUDRATE_DIV_MIN || div > HPM_UART_BAUDRATE_DIV_MAX) {
80007e02:	47f2                	lw	a5,28(sp)
80007e04:	12078463          	beqz	a5,80007f2c <.L24>
80007e08:	4772                	lw	a4,28(sp)
80007e0a:	67c1                	lui	a5,0x10
80007e0c:	12f77063          	bgeu	a4,a5,80007f2c <.L24>
        if ((div * osc * HPM_UART_BAUDRATE_SCALE) > tmp) {
80007e10:	4772                	lw	a4,28(sp)
80007e12:	57b2                	lw	a5,44(sp)
80007e14:	02f70733          	mul	a4,a4,a5
80007e18:	87ba                	mv	a5,a4
80007e1a:	078a                	slli	a5,a5,0x2
80007e1c:	97ba                	add	a5,a5,a4
80007e1e:	00279713          	slli	a4,a5,0x2
80007e22:	97ba                	add	a5,a5,a4
80007e24:	00279713          	slli	a4,a5,0x2
80007e28:	97ba                	add	a5,a5,a4
80007e2a:	078e                	slli	a5,a5,0x3
80007e2c:	893e                	mv	s2,a5
80007e2e:	4981                	li	s3,0
80007e30:	5792                	lw	a5,36(sp)
80007e32:	874e                	mv	a4,s3
80007e34:	00e7ea63          	bltu	a5,a4,80007e48 <.L22>
80007e38:	5792                	lw	a5,36(sp)
80007e3a:	874e                	mv	a4,s3
80007e3c:	02e79a63          	bne	a5,a4,80007e70 <.L13>
80007e40:	5782                	lw	a5,32(sp)
80007e42:	874a                	mv	a4,s2
80007e44:	02e7f663          	bgeu	a5,a4,80007e70 <.L13>

80007e48 <.L22>:
            delta = (uint32_t)((div * osc * HPM_UART_BAUDRATE_SCALE) - tmp);
80007e48:	4772                	lw	a4,28(sp)
80007e4a:	57b2                	lw	a5,44(sp)
80007e4c:	02f70733          	mul	a4,a4,a5
80007e50:	87ba                	mv	a5,a4
80007e52:	078a                	slli	a5,a5,0x2
80007e54:	97ba                	add	a5,a5,a4
80007e56:	00279713          	slli	a4,a5,0x2
80007e5a:	97ba                	add	a5,a5,a4
80007e5c:	00279713          	slli	a4,a5,0x2
80007e60:	97ba                	add	a5,a5,a4
80007e62:	078e                	slli	a5,a5,0x3
80007e64:	873e                	mv	a4,a5
80007e66:	5782                	lw	a5,32(sp)
80007e68:	40f707b3          	sub	a5,a4,a5
80007e6c:	d43e                	sw	a5,40(sp)
80007e6e:	a8b9                	j	80007ecc <.L15>

80007e70 <.L13>:
        } else if ((div * osc * HPM_UART_BAUDRATE_SCALE) < tmp) {
80007e70:	4772                	lw	a4,28(sp)
80007e72:	57b2                	lw	a5,44(sp)
80007e74:	02f70733          	mul	a4,a4,a5
80007e78:	87ba                	mv	a5,a4
80007e7a:	078a                	slli	a5,a5,0x2
80007e7c:	97ba                	add	a5,a5,a4
80007e7e:	00279713          	slli	a4,a5,0x2
80007e82:	97ba                	add	a5,a5,a4
80007e84:	00279713          	slli	a4,a5,0x2
80007e88:	97ba                	add	a5,a5,a4
80007e8a:	078e                	slli	a5,a5,0x3
80007e8c:	8a3e                	mv	s4,a5
80007e8e:	4a81                	li	s5,0
80007e90:	5792                	lw	a5,36(sp)
80007e92:	8756                	mv	a4,s5
80007e94:	00f76a63          	bltu	a4,a5,80007ea8 <.L23>
80007e98:	5792                	lw	a5,36(sp)
80007e9a:	8756                	mv	a4,s5
80007e9c:	02e79863          	bne	a5,a4,80007ecc <.L15>
80007ea0:	5782                	lw	a5,32(sp)
80007ea2:	8752                	mv	a4,s4
80007ea4:	02f77463          	bgeu	a4,a5,80007ecc <.L15>

80007ea8 <.L23>:
            delta = (uint32_t)(tmp - (div * osc * HPM_UART_BAUDRATE_SCALE));
80007ea8:	5682                	lw	a3,32(sp)
80007eaa:	4772                	lw	a4,28(sp)
80007eac:	57b2                	lw	a5,44(sp)
80007eae:	02f70733          	mul	a4,a4,a5
80007eb2:	87ba                	mv	a5,a4
80007eb4:	078a                	slli	a5,a5,0x2
80007eb6:	97ba                	add	a5,a5,a4
80007eb8:	00279713          	slli	a4,a5,0x2
80007ebc:	97ba                	add	a5,a5,a4
80007ebe:	00279713          	slli	a4,a5,0x2
80007ec2:	97ba                	add	a5,a5,a4
80007ec4:	078e                	slli	a5,a5,0x3
80007ec6:	40f687b3          	sub	a5,a3,a5
80007eca:	d43e                	sw	a5,40(sp)

80007ecc <.L15>:
        if (delta && (((delta * 100) / tmp) > HPM_UART_BAUDRATE_TOLERANCE)) {
80007ecc:	57a2                	lw	a5,40(sp)
80007ece:	cb95                	beqz	a5,80007f02 <.L17>
80007ed0:	5722                	lw	a4,40(sp)
80007ed2:	87ba                	mv	a5,a4
80007ed4:	078a                	slli	a5,a5,0x2
80007ed6:	97ba                	add	a5,a5,a4
80007ed8:	00279713          	slli	a4,a5,0x2
80007edc:	97ba                	add	a5,a5,a4
80007ede:	078a                	slli	a5,a5,0x2
80007ee0:	8c3e                	mv	s8,a5
80007ee2:	4c81                	li	s9,0
80007ee4:	5602                	lw	a2,32(sp)
80007ee6:	5692                	lw	a3,36(sp)
80007ee8:	8562                	mv	a0,s8
80007eea:	85e6                	mv	a1,s9
80007eec:	43c010ef          	jal	80009328 <__udivdi3>
80007ef0:	872a                	mv	a4,a0
80007ef2:	87ae                	mv	a5,a1
80007ef4:	86be                	mv	a3,a5
80007ef6:	ee8d                	bnez	a3,80007f30 <.L25>
80007ef8:	86be                	mv	a3,a5
80007efa:	e681                	bnez	a3,80007f02 <.L17>
80007efc:	478d                	li	a5,3
80007efe:	02e7e963          	bltu	a5,a4,80007f30 <.L25>

80007f02 <.L17>:
            *div_out = div;
80007f02:	47f2                	lw	a5,28(sp)
80007f04:	0807c733          	zext.h	a4,a5
80007f08:	4792                	lw	a5,4(sp)
80007f0a:	00e79023          	sh	a4,0(a5) # 10000 <__AHB_SRAM_segment_size__+0x8000>
            *osc_out = (osc == HPM_UART_OSC_MAX) ? 0 : osc; /* osc == 0 in bitfield, oversample rate is 32 */
80007f0e:	5732                	lw	a4,44(sp)
80007f10:	02000793          	li	a5,32
80007f14:	00f70663          	beq	a4,a5,80007f20 <.L19>
80007f18:	57b2                	lw	a5,44(sp)
80007f1a:	0ff7f793          	zext.b	a5,a5
80007f1e:	a011                	j	80007f22 <.L20>

80007f20 <.L19>:
80007f20:	4781                	li	a5,0

80007f22 <.L20>:
80007f22:	4702                	lw	a4,0(sp)
80007f24:	00f70023          	sb	a5,0(a4)
            return true;
80007f28:	4785                	li	a5,1
80007f2a:	a829                	j	80007f44 <.L8>

80007f2c <.L24>:
            continue;
80007f2c:	0001                	nop
80007f2e:	a011                	j	80007f32 <.L12>

80007f30 <.L25>:
            continue;
80007f30:	0001                	nop

80007f32 <.L12>:
    for (osc = HPM_UART_OSC_MIN; osc <= UART_SOC_OVERSAMPLE_MAX; osc += 2) {
80007f32:	57b2                	lw	a5,44(sp)
80007f34:	0789                	addi	a5,a5,2
80007f36:	d63e                	sw	a5,44(sp)

80007f38 <.L9>:
80007f38:	5732                	lw	a4,44(sp)
80007f3a:	02000793          	li	a5,32
80007f3e:	e6e7f2e3          	bgeu	a5,a4,80007da2 <.L21>
    return false;
80007f42:	4781                	li	a5,0

80007f44 <.L8>:
}
80007f44:	853e                	mv	a0,a5
80007f46:	40f6                	lw	ra,92(sp)
80007f48:	4466                	lw	s0,88(sp)
80007f4a:	44d6                	lw	s1,84(sp)
80007f4c:	4946                	lw	s2,80(sp)
80007f4e:	49b6                	lw	s3,76(sp)
80007f50:	4a26                	lw	s4,72(sp)
80007f52:	4a96                	lw	s5,68(sp)
80007f54:	4b06                	lw	s6,64(sp)
80007f56:	5bf2                	lw	s7,60(sp)
80007f58:	5c62                	lw	s8,56(sp)
80007f5a:	5cd2                	lw	s9,52(sp)
80007f5c:	6125                	addi	sp,sp,96
80007f5e:	8082                	ret

Disassembly of section .text.uart_flush:

80007f60 <uart_flush>:
{
80007f60:	1101                	addi	sp,sp,-32
80007f62:	c62a                	sw	a0,12(sp)
    uint32_t retry = 0;
80007f64:	ce02                	sw	zero,28(sp)
    while (!(ptr->LSR & UART_LSR_TEMT_MASK)) {
80007f66:	a811                	j	80007f7a <.L60>

80007f68 <.L63>:
        if (retry > HPM_UART_DRV_RETRY_COUNT) {
80007f68:	4772                	lw	a4,28(sp)
80007f6a:	6785                	lui	a5,0x1
80007f6c:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80007f70:	00e7eb63          	bltu	a5,a4,80007f86 <.L66>
        retry++;
80007f74:	47f2                	lw	a5,28(sp)
80007f76:	0785                	addi	a5,a5,1
80007f78:	ce3e                	sw	a5,28(sp)

80007f7a <.L60>:
    while (!(ptr->LSR & UART_LSR_TEMT_MASK)) {
80007f7a:	47b2                	lw	a5,12(sp)
80007f7c:	5bdc                	lw	a5,52(a5)
80007f7e:	0407f793          	andi	a5,a5,64
80007f82:	d3fd                	beqz	a5,80007f68 <.L63>
80007f84:	a011                	j	80007f88 <.L62>

80007f86 <.L66>:
            break;
80007f86:	0001                	nop

80007f88 <.L62>:
    if (retry > HPM_UART_DRV_RETRY_COUNT) {
80007f88:	4772                	lw	a4,28(sp)
80007f8a:	6785                	lui	a5,0x1
80007f8c:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80007f90:	00e7f463          	bgeu	a5,a4,80007f98 <.L64>
        return status_timeout;
80007f94:	478d                	li	a5,3
80007f96:	a011                	j	80007f9a <.L65>

80007f98 <.L64>:
    return status_success;
80007f98:	4781                	li	a5,0

80007f9a <.L65>:
}
80007f9a:	853e                	mv	a0,a5
80007f9c:	6105                	addi	sp,sp,32
80007f9e:	8082                	ret

Disassembly of section .text.uart_init_rxline_idle_detection:

80007fa0 <uart_init_rxline_idle_detection>:
{
80007fa0:	1101                	addi	sp,sp,-32
80007fa2:	ce06                	sw	ra,28(sp)
80007fa4:	c62a                	sw	a0,12(sp)
80007fa6:	c42e                	sw	a1,8(sp)
    ptr->IDLE_CFG &= ~(UART_IDLE_CFG_RX_IDLE_EN_MASK
80007fa8:	47b2                	lw	a5,12(sp)
80007faa:	43dc                	lw	a5,4(a5)
80007fac:	c007f713          	andi	a4,a5,-1024
80007fb0:	47b2                	lw	a5,12(sp)
80007fb2:	c3d8                	sw	a4,4(a5)
    ptr->IDLE_CFG |= UART_IDLE_CFG_RX_IDLE_EN_SET(rxidle_config.detect_enable)
80007fb4:	47b2                	lw	a5,12(sp)
80007fb6:	43d8                	lw	a4,4(a5)
80007fb8:	00814783          	lbu	a5,8(sp)
80007fbc:	07a2                	slli	a5,a5,0x8
80007fbe:	1007f793          	andi	a5,a5,256
                    | UART_IDLE_CFG_RX_IDLE_THR_SET(rxidle_config.threshold)
80007fc2:	00b14683          	lbu	a3,11(sp)
80007fc6:	8edd                	or	a3,a3,a5
                    | UART_IDLE_CFG_RX_IDLE_COND_SET(rxidle_config.idle_cond);
80007fc8:	00a14783          	lbu	a5,10(sp)
80007fcc:	07a6                	slli	a5,a5,0x9
80007fce:	2007f793          	andi	a5,a5,512
80007fd2:	8fd5                	or	a5,a5,a3
    ptr->IDLE_CFG |= UART_IDLE_CFG_RX_IDLE_EN_SET(rxidle_config.detect_enable)
80007fd4:	8f5d                	or	a4,a4,a5
80007fd6:	47b2                	lw	a5,12(sp)
80007fd8:	c3d8                	sw	a4,4(a5)
    if (rxidle_config.detect_irq_enable) {
80007fda:	00914783          	lbu	a5,9(sp)
80007fde:	c791                	beqz	a5,80007fea <.L93>
        uart_enable_irq(ptr, uart_intr_rx_line_idle);
80007fe0:	800005b7          	lui	a1,0x80000
80007fe4:	4532                	lw	a0,12(sp)
80007fe6:	31ad                	jal	80007c50 <uart_enable_irq>
80007fe8:	a029                	j	80007ff2 <.L94>

80007fea <.L93>:
        uart_disable_irq(ptr, uart_intr_rx_line_idle);
80007fea:	800005b7          	lui	a1,0x80000
80007fee:	4532                	lw	a0,12(sp)
80007ff0:	3191                	jal	80007c34 <uart_disable_irq>

80007ff2 <.L94>:
    return status_success;
80007ff2:	4781                	li	a5,0
}
80007ff4:	853e                	mv	a0,a5
80007ff6:	40f2                	lw	ra,28(sp)
80007ff8:	6105                	addi	sp,sp,32
80007ffa:	8082                	ret

Disassembly of section .text.write_pmp_cfg:

80007ffc <write_pmp_cfg>:
{
80007ffc:	1141                	addi	sp,sp,-16
80007ffe:	c62a                	sw	a0,12(sp)
80008000:	c42e                	sw	a1,8(sp)
    switch (idx) {
80008002:	4722                	lw	a4,8(sp)
80008004:	478d                	li	a5,3
80008006:	04f70163          	beq	a4,a5,80008048 <.L11>
8000800a:	4722                	lw	a4,8(sp)
8000800c:	478d                	li	a5,3
8000800e:	04e7e163          	bltu	a5,a4,80008050 <.L17>
80008012:	4722                	lw	a4,8(sp)
80008014:	4789                	li	a5,2
80008016:	02f70563          	beq	a4,a5,80008040 <.L13>
8000801a:	4722                	lw	a4,8(sp)
8000801c:	4789                	li	a5,2
8000801e:	02e7e963          	bltu	a5,a4,80008050 <.L17>
80008022:	47a2                	lw	a5,8(sp)
80008024:	c791                	beqz	a5,80008030 <.L14>
80008026:	4722                	lw	a4,8(sp)
80008028:	4785                	li	a5,1
8000802a:	00f70763          	beq	a4,a5,80008038 <.L15>
        break;
8000802e:	a00d                	j	80008050 <.L17>

80008030 <.L14>:
        write_csr(CSR_PMPCFG0, value);
80008030:	47b2                	lw	a5,12(sp)
80008032:	3a079073          	csrw	pmpcfg0,a5
        break;
80008036:	a831                	j	80008052 <.L16>

80008038 <.L15>:
        write_csr(CSR_PMPCFG1, value);
80008038:	47b2                	lw	a5,12(sp)
8000803a:	3a179073          	csrw	pmpcfg1,a5
        break;
8000803e:	a811                	j	80008052 <.L16>

80008040 <.L13>:
        write_csr(CSR_PMPCFG2, value);
80008040:	47b2                	lw	a5,12(sp)
80008042:	3a279073          	csrw	pmpcfg2,a5
        break;
80008046:	a031                	j	80008052 <.L16>

80008048 <.L11>:
        write_csr(CSR_PMPCFG3, value);
80008048:	47b2                	lw	a5,12(sp)
8000804a:	3a379073          	csrw	pmpcfg3,a5
        break;
8000804e:	a011                	j	80008052 <.L16>

80008050 <.L17>:
        break;
80008050:	0001                	nop

80008052 <.L16>:
}
80008052:	0001                	nop
80008054:	0141                	addi	sp,sp,16
80008056:	8082                	ret

Disassembly of section .text.write_pma_cfg:

80008058 <write_pma_cfg>:
{
80008058:	1141                	addi	sp,sp,-16
8000805a:	c62a                	sw	a0,12(sp)
8000805c:	c42e                	sw	a1,8(sp)
    switch (idx) {
8000805e:	4722                	lw	a4,8(sp)
80008060:	478d                	li	a5,3
80008062:	04f70163          	beq	a4,a5,800080a4 <.L82>
80008066:	4722                	lw	a4,8(sp)
80008068:	478d                	li	a5,3
8000806a:	04e7e163          	bltu	a5,a4,800080ac <.L88>
8000806e:	4722                	lw	a4,8(sp)
80008070:	4789                	li	a5,2
80008072:	02f70563          	beq	a4,a5,8000809c <.L84>
80008076:	4722                	lw	a4,8(sp)
80008078:	4789                	li	a5,2
8000807a:	02e7e963          	bltu	a5,a4,800080ac <.L88>
8000807e:	47a2                	lw	a5,8(sp)
80008080:	c791                	beqz	a5,8000808c <.L85>
80008082:	4722                	lw	a4,8(sp)
80008084:	4785                	li	a5,1
80008086:	00f70763          	beq	a4,a5,80008094 <.L86>
        break;
8000808a:	a00d                	j	800080ac <.L88>

8000808c <.L85>:
        write_csr(CSR_PMACFG0, value);
8000808c:	47b2                	lw	a5,12(sp)
8000808e:	bc079073          	csrw	0xbc0,a5
        break;
80008092:	a831                	j	800080ae <.L87>

80008094 <.L86>:
        write_csr(CSR_PMACFG1, value);
80008094:	47b2                	lw	a5,12(sp)
80008096:	bc179073          	csrw	0xbc1,a5
        break;
8000809a:	a811                	j	800080ae <.L87>

8000809c <.L84>:
        write_csr(CSR_PMACFG2, value);
8000809c:	47b2                	lw	a5,12(sp)
8000809e:	bc279073          	csrw	0xbc2,a5
        break;
800080a2:	a031                	j	800080ae <.L87>

800080a4 <.L82>:
        write_csr(CSR_PMACFG3, value);
800080a4:	47b2                	lw	a5,12(sp)
800080a6:	bc379073          	csrw	0xbc3,a5
        break;
800080aa:	a011                	j	800080ae <.L87>

800080ac <.L88>:
        break;
800080ac:	0001                	nop

800080ae <.L87>:
}
800080ae:	0001                	nop
800080b0:	0141                	addi	sp,sp,16
800080b2:	8082                	ret

Disassembly of section .text.pmp_config:

800080b4 <pmp_config>:

    return status;
}

hpm_stat_t pmp_config(const pmp_entry_t *entry, uint32_t num_of_entries)
{
800080b4:	7139                	addi	sp,sp,-64
800080b6:	de06                	sw	ra,60(sp)
800080b8:	c62a                	sw	a0,12(sp)
800080ba:	c42e                	sw	a1,8(sp)
    hpm_stat_t status = status_invalid_argument;
800080bc:	4789                	li	a5,2
800080be:	d63e                	sw	a5,44(sp)
    do {
        HPM_BREAK_IF((entry == NULL) || (num_of_entries < 1U) || (num_of_entries > PMP_ENTRY_MAX));
800080c0:	47b2                	lw	a5,12(sp)
800080c2:	0e078463          	beqz	a5,800081aa <.L142>
800080c6:	47a2                	lw	a5,8(sp)
800080c8:	c3ed                	beqz	a5,800081aa <.L142>
800080ca:	4722                	lw	a4,8(sp)
800080cc:	47c1                	li	a5,16
800080ce:	0ce7ee63          	bltu	a5,a4,800081aa <.L142>

        status = status_success;
800080d2:	d602                	sw	zero,44(sp)

800080d4 <.LBB47>:
        for (uint32_t i = 0; i < num_of_entries; i++) {
800080d4:	d402                	sw	zero,40(sp)
800080d6:	a0d1                	j	8000819a <.L143>

800080d8 <.L146>:
            uint32_t idx = i / 4;
800080d8:	57a2                	lw	a5,40(sp)
800080da:	8389                	srli	a5,a5,0x2
800080dc:	d23e                	sw	a5,36(sp)
            uint32_t offset = (i * 8) & 0x1F;
800080de:	57a2                	lw	a5,40(sp)
800080e0:	078e                	slli	a5,a5,0x3
800080e2:	8be1                	andi	a5,a5,24
800080e4:	d03e                	sw	a5,32(sp)
            uint32_t pmp_cfg = read_pmp_cfg(idx);
800080e6:	5512                	lw	a0,36(sp)
800080e8:	ccdfc0ef          	jal	80004db4 <read_pmp_cfg>
800080ec:	ce2a                	sw	a0,28(sp)

            /* Check if the PMP entry is locked */
            uint32_t pmpi_cfg = (pmp_cfg & (0xFFUL << offset)) >> offset;
800080ee:	5782                	lw	a5,32(sp)
800080f0:	0ff00713          	li	a4,255
800080f4:	00f71733          	sll	a4,a4,a5
800080f8:	47f2                	lw	a5,28(sp)
800080fa:	8f7d                	and	a4,a4,a5
800080fc:	5782                	lw	a5,32(sp)
800080fe:	00f757b3          	srl	a5,a4,a5
80008102:	cc3e                	sw	a5,24(sp)
            if ((pmpi_cfg & PMP_REG_LOCK_MASK) != 0) {
80008104:	47e2                	lw	a5,24(sp)
80008106:	0807f793          	andi	a5,a5,128
8000810a:	c781                	beqz	a5,80008112 <.L144>
                status = status_fail;
8000810c:	4785                	li	a5,1
8000810e:	d63e                	sw	a5,44(sp)
                break;
80008110:	a849                	j	800081a2 <.L145>

80008112 <.L144>:
            }

            pmp_cfg &= ~(0xFFUL << offset);
80008112:	5782                	lw	a5,32(sp)
80008114:	0ff00713          	li	a4,255
80008118:	00f717b3          	sll	a5,a4,a5
8000811c:	fff7c793          	not	a5,a5
80008120:	4772                	lw	a4,28(sp)
80008122:	8ff9                	and	a5,a5,a4
80008124:	ce3e                	sw	a5,28(sp)
            pmp_cfg |= ((uint32_t)entry->pmp_cfg.val) << offset;
80008126:	47b2                	lw	a5,12(sp)
80008128:	0007c783          	lbu	a5,0(a5)
8000812c:	873e                	mv	a4,a5
8000812e:	5782                	lw	a5,32(sp)
80008130:	00f717b3          	sll	a5,a4,a5
80008134:	4772                	lw	a4,28(sp)
80008136:	8fd9                	or	a5,a5,a4
80008138:	ce3e                	sw	a5,28(sp)
            write_pmp_addr(entry->pmp_addr, i);
8000813a:	47b2                	lw	a5,12(sp)
8000813c:	43dc                	lw	a5,4(a5)
8000813e:	55a2                	lw	a1,40(sp)
80008140:	853e                	mv	a0,a5
80008142:	ce1fc0ef          	jal	80004e22 <write_pmp_addr>
            write_pmp_cfg(pmp_cfg, idx);
80008146:	5592                	lw	a1,36(sp)
80008148:	4572                	lw	a0,28(sp)
8000814a:	3d4d                	jal	80007ffc <write_pmp_cfg>
#if (!defined(PMP_SUPPORT_PMA)) || (defined(PMP_SUPPORT_PMA) && (PMP_SUPPORT_PMA == 1))
            uint32_t pma_cfg = read_pma_cfg(idx);
8000814c:	5512                	lw	a0,36(sp)
8000814e:	d7bfc0ef          	jal	80004ec8 <read_pma_cfg>
80008152:	ca2a                	sw	a0,20(sp)
            pma_cfg &= ~(0xFFUL << offset);
80008154:	5782                	lw	a5,32(sp)
80008156:	0ff00713          	li	a4,255
8000815a:	00f717b3          	sll	a5,a4,a5
8000815e:	fff7c793          	not	a5,a5
80008162:	4752                	lw	a4,20(sp)
80008164:	8ff9                	and	a5,a5,a4
80008166:	ca3e                	sw	a5,20(sp)
            pma_cfg |= ((uint32_t)entry->pma_cfg.val) << offset;
80008168:	47b2                	lw	a5,12(sp)
8000816a:	0087c783          	lbu	a5,8(a5)
8000816e:	873e                	mv	a4,a5
80008170:	5782                	lw	a5,32(sp)
80008172:	00f717b3          	sll	a5,a4,a5
80008176:	4752                	lw	a4,20(sp)
80008178:	8fd9                	or	a5,a5,a4
8000817a:	ca3e                	sw	a5,20(sp)
            write_pma_cfg(pma_cfg, idx);
8000817c:	5592                	lw	a1,36(sp)
8000817e:	4552                	lw	a0,20(sp)
80008180:	3de1                	jal	80008058 <write_pma_cfg>
            write_pma_addr(entry->pma_addr, i);
80008182:	47b2                	lw	a5,12(sp)
80008184:	47dc                	lw	a5,12(a5)
80008186:	55a2                	lw	a1,40(sp)
80008188:	853e                	mv	a0,a5
8000818a:	dadfc0ef          	jal	80004f36 <write_pma_addr>
#endif
            ++entry;
8000818e:	47b2                	lw	a5,12(sp)
80008190:	07c1                	addi	a5,a5,16
80008192:	c63e                	sw	a5,12(sp)

80008194 <.LBE48>:
        for (uint32_t i = 0; i < num_of_entries; i++) {
80008194:	57a2                	lw	a5,40(sp)
80008196:	0785                	addi	a5,a5,1
80008198:	d43e                	sw	a5,40(sp)

8000819a <.L143>:
8000819a:	5722                	lw	a4,40(sp)
8000819c:	47a2                	lw	a5,8(sp)
8000819e:	f2f76de3          	bltu	a4,a5,800080d8 <.L146>

800081a2 <.L145>:
        }

        /* Only call fencei if all entries were configured successfully */
        if (status == status_success) {
800081a2:	57b2                	lw	a5,44(sp)
800081a4:	e399                	bnez	a5,800081aa <.L142>
            fencei();
800081a6:	0000100f          	fence.i

800081aa <.L142>:
        }

    } while (false);

    return status;
800081aa:	57b2                	lw	a5,44(sp)
}
800081ac:	853e                	mv	a0,a5
800081ae:	50f2                	lw	ra,60(sp)
800081b0:	6121                	addi	sp,sp,64
800081b2:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_lock:

800081b4 <pwmv2_shadow_register_lock>:
{
800081b4:	1141                	addi	sp,sp,-16
800081b6:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
800081b8:	47b2                	lw	a5,12(sp)
800081ba:	5ff8                	lw	a4,124(a5)
800081bc:	800007b7          	lui	a5,0x80000
800081c0:	8f5d                	or	a4,a4,a5
800081c2:	47b2                	lw	a5,12(sp)
800081c4:	dff8                	sw	a4,124(a5)
}
800081c6:	0001                	nop
800081c8:	0141                	addi	sp,sp,16
800081ca:	8082                	ret

Disassembly of section .text.pwmv2_set_shadow_val:

800081cc <pwmv2_set_shadow_val>:
{
800081cc:	1141                	addi	sp,sp,-16
800081ce:	c62a                	sw	a0,12(sp)
800081d0:	87ae                	mv	a5,a1
800081d2:	c232                	sw	a2,4(sp)
800081d4:	00f105a3          	sb	a5,11(sp)
800081d8:	87b6                	mv	a5,a3
800081da:	00f10523          	sb	a5,10(sp)
800081de:	87ba                	mv	a5,a4
800081e0:	00f104a3          	sb	a5,9(sp)
    pwm_x->SHADOW_VAL[index] = PWMV2_SHADOW_VAL_VALUE_SET(((value << 8) | (enable_half_cycle << 7) | (high_resolution_tick)));
800081e4:	4792                	lw	a5,4(sp)
800081e6:	00879713          	slli	a4,a5,0x8
800081ea:	00914783          	lbu	a5,9(sp)
800081ee:	079e                	slli	a5,a5,0x7
800081f0:	00f766b3          	or	a3,a4,a5
800081f4:	00a14703          	lbu	a4,10(sp)
800081f8:	00b14783          	lbu	a5,11(sp)
800081fc:	8f55                	or	a4,a4,a3
800081fe:	46b2                	lw	a3,12(sp)
80008200:	078a                	slli	a5,a5,0x2
80008202:	97b6                	add	a5,a5,a3
80008204:	c798                	sw	a4,8(a5)
}
80008206:	0001                	nop
80008208:	0141                	addi	sp,sp,16
8000820a:	8082                	ret

Disassembly of section .text.pwmv2_set_dead_area_hrpwm:

8000820c <pwmv2_set_dead_area_hrpwm>:
{
8000820c:	1141                	addi	sp,sp,-16
8000820e:	c62a                	sw	a0,12(sp)
80008210:	87ae                	mv	a5,a1
80008212:	8736                	mv	a4,a3
80008214:	00f105a3          	sb	a5,11(sp)
80008218:	87b2                	mv	a5,a2
8000821a:	00f11423          	sh	a5,8(sp)
8000821e:	87ba                	mv	a5,a4
80008220:	00f10523          	sb	a5,10(sp)
    pwm_x->PWM[chn].DEAD_AREA = PWMV2_PWM_DEAD_AREA_DEAD_AREA_SET(((uint32_t)dead_cycle << 8) | dead_hrpwm);
80008224:	00815783          	lhu	a5,8(sp)
80008228:	00879713          	slli	a4,a5,0x8
8000822c:	00a14783          	lbu	a5,10(sp)
80008230:	00f766b3          	or	a3,a4,a5
80008234:	00b14783          	lbu	a5,11(sp)
80008238:	01000737          	lui	a4,0x1000
8000823c:	177d                	addi	a4,a4,-1 # ffffff <__FLASH_segment_size__+0x2fff>
8000823e:	8f75                	and	a4,a4,a3
80008240:	46b2                	lw	a3,12(sp)
80008242:	07c1                	addi	a5,a5,16 # 80000010 <_extram_size+0x7e000010>
80008244:	0792                	slli	a5,a5,0x4
80008246:	97b6                	add	a5,a5,a3
80008248:	c798                	sw	a4,8(a5)
}
8000824a:	0001                	nop
8000824c:	0141                	addi	sp,sp,16
8000824e:	8082                	ret

Disassembly of section .text.pwmv2_deinit:

80008250 <pwmv2_deinit>:
{
80008250:	1101                	addi	sp,sp,-32
80008252:	c62a                	sw	a0,12(sp)
    pwm_x->IRQ_EN_CMP = 0;
80008254:	47b2                	lw	a5,12(sp)
80008256:	4207a823          	sw	zero,1072(a5)
    pwm_x->IRQ_EN_RELOAD = 0;
8000825a:	47b2                	lw	a5,12(sp)
8000825c:	4207aa23          	sw	zero,1076(a5)
    pwm_x->IRQ_EN_CAP_POS = 0;
80008260:	47b2                	lw	a5,12(sp)
80008262:	4207ac23          	sw	zero,1080(a5)
    pwm_x->IRQ_EN_CAP_NEG = 0;
80008266:	47b2                	lw	a5,12(sp)
80008268:	4207ae23          	sw	zero,1084(a5)
    pwm_x->IRQ_EN_FAULT = 0;
8000826c:	47b2                	lw	a5,12(sp)
8000826e:	4407a023          	sw	zero,1088(a5)
    pwm_x->IRQ_EN_BURSTEND = 0;
80008272:	47b2                	lw	a5,12(sp)
80008274:	4407a223          	sw	zero,1092(a5)
    pwm_x->IRQ_EN = 0;
80008278:	47b2                	lw	a5,12(sp)
8000827a:	4007a223          	sw	zero,1028(a5)
    pwm_x->DMA_EN = 0;
8000827e:	47b2                	lw	a5,12(sp)
80008280:	4807a023          	sw	zero,1152(a5)
    pwm_x->IRQ_STS = pwm_x->IRQ_STS;
80008284:	47b2                	lw	a5,12(sp)
80008286:	4007a703          	lw	a4,1024(a5)
8000828a:	47b2                	lw	a5,12(sp)
8000828c:	40e7a023          	sw	a4,1024(a5)
    pwm_x->IRQ_STS_CMP = pwm_x->IRQ_STS_CMP;
80008290:	47b2                	lw	a5,12(sp)
80008292:	4107a703          	lw	a4,1040(a5)
80008296:	47b2                	lw	a5,12(sp)
80008298:	40e7a823          	sw	a4,1040(a5)
    pwm_x->IRQ_STS_RELOAD = pwm_x->IRQ_STS_RELOAD;
8000829c:	47b2                	lw	a5,12(sp)
8000829e:	4147a703          	lw	a4,1044(a5)
800082a2:	47b2                	lw	a5,12(sp)
800082a4:	40e7aa23          	sw	a4,1044(a5)
    pwm_x->IRQ_STS_CAP_POS = pwm_x->IRQ_STS_CAP_POS;
800082a8:	47b2                	lw	a5,12(sp)
800082aa:	4187a703          	lw	a4,1048(a5)
800082ae:	47b2                	lw	a5,12(sp)
800082b0:	40e7ac23          	sw	a4,1048(a5)
    pwm_x->IRQ_STS_CAP_NEG = pwm_x->IRQ_STS_CAP_NEG;
800082b4:	47b2                	lw	a5,12(sp)
800082b6:	41c7a703          	lw	a4,1052(a5)
800082ba:	47b2                	lw	a5,12(sp)
800082bc:	40e7ae23          	sw	a4,1052(a5)
    pwm_x->IRQ_STS_FAULT = pwm_x->IRQ_STS_FAULT;
800082c0:	47b2                	lw	a5,12(sp)
800082c2:	4207a703          	lw	a4,1056(a5)
800082c6:	47b2                	lw	a5,12(sp)
800082c8:	42e7a023          	sw	a4,1056(a5)
    pwm_x->IRQ_STS_BURSTEND = pwm_x->IRQ_STS_BURSTEND;
800082cc:	47b2                	lw	a5,12(sp)
800082ce:	4247a703          	lw	a4,1060(a5)
800082d2:	47b2                	lw	a5,12(sp)
800082d4:	42e7a223          	sw	a4,1060(a5)
    pwm_x->GLB_CTRL = 0;
800082d8:	47b2                	lw	a5,12(sp)
800082da:	1e07a823          	sw	zero,496(a5)
    pwm_x->GLB_CTRL2 = 0;
800082de:	47b2                	lw	a5,12(sp)
800082e0:	1e07aa23          	sw	zero,500(a5)
    pwm_x->CNT_GLBCFG = 0;
800082e4:	47b2                	lw	a5,12(sp)
800082e6:	5407a023          	sw	zero,1344(a5)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_RESET_MASK;
800082ea:	47b2                	lw	a5,12(sp)
800082ec:	5407a703          	lw	a4,1344(a5)
800082f0:	6785                	lui	a5,0x1
800082f2:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
800082f6:	8f5d                	or	a4,a4,a5
800082f8:	47b2                	lw	a5,12(sp)
800082fa:	54e7a023          	sw	a4,1344(a5)

800082fe <.LBB2>:
    for (uint8_t i = 0; i < PWM_SOC_CMP_MAX_COUNT; i++) {
800082fe:	00010fa3          	sb	zero,31(sp)
80008302:	a839                	j	80008320 <.L12>

80008304 <.L13>:
        pwm_x->CMP[i].CFG = 0;
80008304:	01f14783          	lbu	a5,31(sp)
80008308:	4732                	lw	a4,12(sp)
8000830a:	08078793          	addi	a5,a5,128
8000830e:	0792                	slli	a5,a5,0x4
80008310:	97ba                	add	a5,a5,a4
80008312:	0007a023          	sw	zero,0(a5)
    for (uint8_t i = 0; i < PWM_SOC_CMP_MAX_COUNT; i++) {
80008316:	01f14783          	lbu	a5,31(sp)
8000831a:	0785                	addi	a5,a5,1
8000831c:	00f10fa3          	sb	a5,31(sp)

80008320 <.L12>:
80008320:	01f14703          	lbu	a4,31(sp)
80008324:	47dd                	li	a5,23
80008326:	fce7ffe3          	bgeu	a5,a4,80008304 <.L13>

8000832a <.LBB3>:
    for (uint8_t i = 0; i < PWM_SOC_OUTPUT_TO_PWM_MAX_COUNT; i++) {
8000832a:	00010f23          	sb	zero,30(sp)
8000832e:	a83d                	j	8000836c <.L14>

80008330 <.L15>:
        pwm_x->PWM[i].CFG0 = 0;
80008330:	01e14783          	lbu	a5,30(sp)
80008334:	4732                	lw	a4,12(sp)
80008336:	07c1                	addi	a5,a5,16
80008338:	0792                	slli	a5,a5,0x4
8000833a:	97ba                	add	a5,a5,a4
8000833c:	0007a023          	sw	zero,0(a5)
        pwm_x->PWM[i].CFG1 = PWMV2_PWM_CFG1_FORCE_TIME_SET(pwm_force_none);
80008340:	01e14783          	lbu	a5,30(sp)
80008344:	4732                	lw	a4,12(sp)
80008346:	07c1                	addi	a5,a5,16
80008348:	0792                	slli	a5,a5,0x4
8000834a:	97ba                	add	a5,a5,a4
8000834c:	00030737          	lui	a4,0x30
80008350:	c3d8                	sw	a4,4(a5)
        pwm_x->PWM[i].DEAD_AREA = 0;
80008352:	01e14783          	lbu	a5,30(sp)
80008356:	4732                	lw	a4,12(sp)
80008358:	07c1                	addi	a5,a5,16
8000835a:	0792                	slli	a5,a5,0x4
8000835c:	97ba                	add	a5,a5,a4
8000835e:	0007a423          	sw	zero,8(a5)
    for (uint8_t i = 0; i < PWM_SOC_OUTPUT_TO_PWM_MAX_COUNT; i++) {
80008362:	01e14783          	lbu	a5,30(sp)
80008366:	0785                	addi	a5,a5,1
80008368:	00f10f23          	sb	a5,30(sp)

8000836c <.L14>:
8000836c:	01e14703          	lbu	a4,30(sp)
80008370:	479d                	li	a5,7
80008372:	fae7ffe3          	bgeu	a5,a4,80008330 <.L15>

80008376 <.LBB4>:
    for (uint8_t i = 0; i < PWM_SOC_CALCULATE_MAX_COUNT; i++) {
80008376:	00010ea3          	sb	zero,29(sp)
8000837a:	a805                	j	800083aa <.L16>

8000837c <.L17>:
        pwm_x->CAL[i].CFG0 = 0;
8000837c:	01d14783          	lbu	a5,29(sp)
80008380:	4732                	lw	a4,12(sp)
80008382:	06078793          	addi	a5,a5,96
80008386:	0792                	slli	a5,a5,0x4
80008388:	97ba                	add	a5,a5,a4
8000838a:	0007a023          	sw	zero,0(a5)
        pwm_x->CAL[i].CFG1 = 0;
8000838e:	01d14783          	lbu	a5,29(sp)
80008392:	4732                	lw	a4,12(sp)
80008394:	06078793          	addi	a5,a5,96
80008398:	0792                	slli	a5,a5,0x4
8000839a:	97ba                	add	a5,a5,a4
8000839c:	0007a223          	sw	zero,4(a5)
    for (uint8_t i = 0; i < PWM_SOC_CALCULATE_MAX_COUNT; i++) {
800083a0:	01d14783          	lbu	a5,29(sp)
800083a4:	0785                	addi	a5,a5,1
800083a6:	00f10ea3          	sb	a5,29(sp)

800083aa <.L16>:
800083aa:	01d14703          	lbu	a4,29(sp)
800083ae:	47bd                	li	a5,15
800083b0:	fce7f6e3          	bgeu	a5,a4,8000837c <.L17>

800083b4 <.LBE4>:
}
800083b4:	0001                	nop
800083b6:	0001                	nop
800083b8:	6105                	addi	sp,sp,32
800083ba:	8082                	ret

Disassembly of section .text.pwmv2_config_cmp:

800083bc <pwmv2_config_cmp>:
{
800083bc:	1101                	addi	sp,sp,-32
800083be:	ce06                	sw	ra,28(sp)
800083c0:	c62a                	sw	a0,12(sp)
800083c2:	87ae                	mv	a5,a1
800083c4:	c232                	sw	a2,4(sp)
800083c6:	00f105a3          	sb	a5,11(sp)
    pwmv2_select_cmp_source(pwm_x, index, config->cmp_source, config->cmp_source_index);
800083ca:	4792                	lw	a5,4(sp)
800083cc:	0067c703          	lbu	a4,6(a5)
800083d0:	4792                	lw	a5,4(sp)
800083d2:	0087c683          	lbu	a3,8(a5)
800083d6:	00b14783          	lbu	a5,11(sp)
800083da:	863a                	mv	a2,a4
800083dc:	85be                	mv	a1,a5
800083de:	4532                	lw	a0,12(sp)
800083e0:	cb7fc0ef          	jal	80005096 <pwmv2_select_cmp_source>
    pwmv2_cmp_update_trig_time(pwm_x, index, config->update_trigger);
800083e4:	4792                	lw	a5,4(sp)
800083e6:	00a7c703          	lbu	a4,10(a5)
800083ea:	00b14783          	lbu	a5,11(sp)
800083ee:	863a                	mv	a2,a4
800083f0:	85be                	mv	a1,a5
800083f2:	4532                	lw	a0,12(sp)
800083f4:	c51fc0ef          	jal	80005044 <pwmv2_cmp_update_trig_time>
    if (config->update_trigger == pwm_shadow_register_update_on_trigmux) {
800083f8:	4792                	lw	a5,4(sp)
800083fa:	00a7c703          	lbu	a4,10(a5)
800083fe:	478d                	li	a5,3
80008400:	00f71c63          	bne	a4,a5,80008418 <.L19>
        pwmv2_select_cmp_trigmux(pwm_x, index, config->update_trigger_index);
80008404:	4792                	lw	a5,4(sp)
80008406:	00b7c703          	lbu	a4,11(a5)
8000840a:	00b14783          	lbu	a5,11(sp)
8000840e:	863a                	mv	a2,a4
80008410:	85be                	mv	a1,a5
80008412:	4532                	lw	a0,12(sp)
80008414:	bdffc0ef          	jal	80004ff2 <pwmv2_select_cmp_trigmux>

80008418 <.L19>:
    if (index >= PWM_CMP_UNABLE_OUTPUT_INDEX) {
80008418:	00b14703          	lbu	a4,11(sp)
8000841c:	47bd                	li	a5,15
8000841e:	00e7fc63          	bgeu	a5,a4,80008436 <.L20>
        pwmv2_cmp_select_counter(pwm_x, index, config->cmp_source_index);
80008422:	4792                	lw	a5,4(sp)
80008424:	0087c703          	lbu	a4,8(a5)
80008428:	00b14783          	lbu	a5,11(sp)
8000842c:	863a                	mv	a2,a4
8000842e:	85be                	mv	a1,a5
80008430:	4532                	lw	a0,12(sp)
80008432:	cc3fc0ef          	jal	800050f4 <pwmv2_cmp_select_counter>

80008436 <.L20>:
    if (config->cmp_source == cmp_value_from_shadow_val) {
80008436:	4792                	lw	a5,4(sp)
80008438:	0067c783          	lbu	a5,6(a5)
8000843c:	e7a9                	bnez	a5,80008486 <.L24>
        pwmv2_shadow_register_unlock(pwm_x);
8000843e:	4532                	lw	a0,12(sp)
80008440:	b9dfc0ef          	jal	80004fdc <pwmv2_shadow_register_unlock>
        if (config->enable_hrcmp) {
80008444:	4792                	lw	a5,4(sp)
80008446:	0057c783          	lbu	a5,5(a5)
8000844a:	c385                	beqz	a5,8000846a <.L22>
            pwmv2_set_shadow_val(pwm_x, config->cmp_source_index, config->cmp, config->hrcmp, config->enable_half_cmp);
8000844c:	4792                	lw	a5,4(sp)
8000844e:	0087c583          	lbu	a1,8(a5)
80008452:	4792                	lw	a5,4(sp)
80008454:	4390                	lw	a2,0(a5)
80008456:	4792                	lw	a5,4(sp)
80008458:	00c7c683          	lbu	a3,12(a5)
8000845c:	4792                	lw	a5,4(sp)
8000845e:	0047c783          	lbu	a5,4(a5)
80008462:	873e                	mv	a4,a5
80008464:	4532                	lw	a0,12(sp)
80008466:	339d                	jal	800081cc <pwmv2_set_shadow_val>
80008468:	a829                	j	80008482 <.L23>

8000846a <.L22>:
            pwmv2_set_shadow_val(pwm_x, config->cmp_source_index, config->cmp, 0, config->enable_half_cmp);
8000846a:	4792                	lw	a5,4(sp)
8000846c:	0087c583          	lbu	a1,8(a5)
80008470:	4792                	lw	a5,4(sp)
80008472:	4390                	lw	a2,0(a5)
80008474:	4792                	lw	a5,4(sp)
80008476:	0047c783          	lbu	a5,4(a5)
8000847a:	873e                	mv	a4,a5
8000847c:	4681                	li	a3,0
8000847e:	4532                	lw	a0,12(sp)
80008480:	33b1                	jal	800081cc <pwmv2_set_shadow_val>

80008482 <.L23>:
        pwmv2_shadow_register_lock(pwm_x);
80008482:	4532                	lw	a0,12(sp)
80008484:	3b05                	jal	800081b4 <pwmv2_shadow_register_lock>

80008486 <.L24>:
}
80008486:	0001                	nop
80008488:	40f2                	lw	ra,28(sp)
8000848a:	6105                	addi	sp,sp,32
8000848c:	8082                	ret

Disassembly of section .text.pwmv2_setup_waveform_in_pair:

8000848e <pwmv2_setup_waveform_in_pair>:
}

hpm_stat_t pwmv2_setup_waveform_in_pair(PWMV2_Type *pwm_x, pwm_channel_t chn,
                        pwmv2_pair_config_t *pwm_pair_config, uint8_t cmp_start_index,
                        pwmv2_cmp_config_t *cmp, uint8_t cmp_num)
{
8000848e:	7179                	addi	sp,sp,-48
80008490:	d606                	sw	ra,44(sp)
80008492:	c62a                	sw	a0,12(sp)
80008494:	c232                	sw	a2,4(sp)
80008496:	c03a                	sw	a4,0(sp)
80008498:	873e                	mv	a4,a5
8000849a:	87ae                	mv	a5,a1
8000849c:	00f105a3          	sb	a5,11(sp)
800084a0:	87b6                	mv	a5,a3
800084a2:	00f10523          	sb	a5,10(sp)
800084a6:	87ba                	mv	a5,a4
800084a8:	00f104a3          	sb	a5,9(sp)
    uint8_t i;

    for (i =  0; i < cmp_num; i++) {
800084ac:	00010fa3          	sb	zero,31(sp)
800084b0:	a03d                	j	800084de <.L34>

800084b2 <.L35>:
        pwmv2_config_cmp(pwm_x, cmp_start_index + i, &cmp[i]);
800084b2:	00a14783          	lbu	a5,10(sp)
800084b6:	873e                	mv	a4,a5
800084b8:	01f14783          	lbu	a5,31(sp)
800084bc:	97ba                	add	a5,a5,a4
800084be:	0ff7f693          	zext.b	a3,a5
800084c2:	01f14783          	lbu	a5,31(sp)
800084c6:	0792                	slli	a5,a5,0x4
800084c8:	4702                	lw	a4,0(sp)
800084ca:	97ba                	add	a5,a5,a4
800084cc:	863e                	mv	a2,a5
800084ce:	85b6                	mv	a1,a3
800084d0:	4532                	lw	a0,12(sp)
800084d2:	35ed                	jal	800083bc <pwmv2_config_cmp>
    for (i =  0; i < cmp_num; i++) {
800084d4:	01f14783          	lbu	a5,31(sp)
800084d8:	0785                	addi	a5,a5,1
800084da:	00f10fa3          	sb	a5,31(sp)

800084de <.L34>:
800084de:	01f14703          	lbu	a4,31(sp)
800084e2:	00914783          	lbu	a5,9(sp)
800084e6:	fcf766e3          	bltu	a4,a5,800084b2 <.L35>
    }
    pwmv2_config_pwm(pwm_x, chn, &pwm_pair_config->pwm[0], true);
800084ea:	4712                	lw	a4,4(sp)
800084ec:	00b14783          	lbu	a5,11(sp)
800084f0:	4685                	li	a3,1
800084f2:	863a                	mv	a2,a4
800084f4:	85be                	mv	a1,a5
800084f6:	4532                	lw	a0,12(sp)
800084f8:	cadfc0ef          	jal	800051a4 <pwmv2_config_pwm>
    pwmv2_config_pwm(pwm_x, chn + 1, &pwm_pair_config->pwm[1], true);
800084fc:	00b14783          	lbu	a5,11(sp)
80008500:	0785                	addi	a5,a5,1
80008502:	0ff7f713          	zext.b	a4,a5
80008506:	4792                	lw	a5,4(sp)
80008508:	07f1                	addi	a5,a5,28
8000850a:	4685                	li	a3,1
8000850c:	863e                	mv	a2,a5
8000850e:	85ba                	mv	a1,a4
80008510:	4532                	lw	a0,12(sp)
80008512:	c93fc0ef          	jal	800051a4 <pwmv2_config_pwm>

    return status_success;
80008516:	4781                	li	a5,0
}
80008518:	853e                	mv	a0,a5
8000851a:	50b2                	lw	ra,44(sp)
8000851c:	6145                	addi	sp,sp,48
8000851e:	8082                	ret

Disassembly of section .text.pllctlv2_get_pll_freq_in_hz:

80008520 <pllctlv2_get_pll_freq_in_hz>:
        }
    }
}

uint32_t pllctlv2_get_pll_freq_in_hz(PLLCTLV2_Type *ptr, pllctlv2_pll_t pll)
{
80008520:	7139                	addi	sp,sp,-64
80008522:	de06                	sw	ra,60(sp)
80008524:	c62a                	sw	a0,12(sp)
80008526:	87ae                	mv	a5,a1
80008528:	00f105a3          	sb	a5,11(sp)
    uint32_t freq = 0;
8000852c:	d602                	sw	zero,44(sp)
    if ((ptr != NULL) && (pll < PLLCTL_SOC_PLL_MAX_COUNT)) {
8000852e:	47b2                	lw	a5,12(sp)
80008530:	12078963          	beqz	a5,80008662 <.L34>
80008534:	00b14703          	lbu	a4,11(sp)
80008538:	4789                	li	a5,2
8000853a:	12e7e463          	bltu	a5,a4,80008662 <.L34>

8000853e <.LBB3>:
        uint32_t mfi = PLLCTLV2_PLL_MFI_MFI_GET(ptr->PLL[pll].MFI);
8000853e:	00b14783          	lbu	a5,11(sp)
80008542:	4732                	lw	a4,12(sp)
80008544:	0785                	addi	a5,a5,1
80008546:	079e                	slli	a5,a5,0x7
80008548:	97ba                	add	a5,a5,a4
8000854a:	439c                	lw	a5,0(a5)
8000854c:	07f7f793          	andi	a5,a5,127
80008550:	d23e                	sw	a5,36(sp)
        uint32_t mfn = PLLCTLV2_PLL_MFN_MFN_GET(ptr->PLL[pll].MFN);
80008552:	00b14783          	lbu	a5,11(sp)
80008556:	4732                	lw	a4,12(sp)
80008558:	0785                	addi	a5,a5,1
8000855a:	079e                	slli	a5,a5,0x7
8000855c:	97ba                	add	a5,a5,a4
8000855e:	43d8                	lw	a4,4(a5)
80008560:	400007b7          	lui	a5,0x40000
80008564:	17fd                	addi	a5,a5,-1 # 3fffffff <_extram_size+0x3dffffff>
80008566:	8ff9                	and	a5,a5,a4
80008568:	d03e                	sw	a5,32(sp)
        uint32_t mfd = PLLCTLV2_PLL_MFD_MFD_GET(ptr->PLL[pll].MFD);
8000856a:	00b14783          	lbu	a5,11(sp)
8000856e:	4732                	lw	a4,12(sp)
80008570:	0785                	addi	a5,a5,1
80008572:	079e                	slli	a5,a5,0x7
80008574:	97ba                	add	a5,a5,a4
80008576:	4798                	lw	a4,8(a5)
80008578:	400007b7          	lui	a5,0x40000
8000857c:	17fd                	addi	a5,a5,-1 # 3fffffff <_extram_size+0x3dffffff>
8000857e:	8ff9                	and	a5,a5,a4
80008580:	ce3e                	sw	a5,28(sp)
        /* Trade-off for avoiding the float computing.
         * Ensure both `mfd` and `PLLCTLV2_PLL_XTAL_FREQ` are n * `FREQ_1MHz`, n is a positive integer
         */
        assert((mfd / FREQ_1MHz) * FREQ_1MHz == mfd);
80008582:	4772                	lw	a4,28(sp)
80008584:	431be7b7          	lui	a5,0x431be
80008588:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
8000858c:	02f737b3          	mulhu	a5,a4,a5
80008590:	83c9                	srli	a5,a5,0x12
80008592:	000f46b7          	lui	a3,0xf4
80008596:	24068693          	addi	a3,a3,576 # f4240 <__AXI_SRAM_segment_size__+0x74240>
8000859a:	02d787b3          	mul	a5,a5,a3
8000859e:	40f707b3          	sub	a5,a4,a5
800085a2:	cb89                	beqz	a5,800085b4 <.L35>
800085a4:	06f00613          	li	a2,111
800085a8:	0fc18593          	addi	a1,gp,252 # 80003994 <.LC0>
800085ac:	13c18513          	addi	a0,gp,316 # 800039d4 <.LC1>
800085b0:	952fd0ef          	jal	80005702 <__SEGGER_RTL_X_assert>

800085b4 <.L35>:
        assert((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * FREQ_1MHz == PLLCTLV2_PLL_XTAL_FREQ);

        uint32_t scaled_num;
        uint32_t scaled_denom;
        uint32_t shifted_mfn;
        uint32_t max_mfn = 0xFFFFFFFF / (PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz);
800085b4:	0aaab7b7          	lui	a5,0xaaab
800085b8:	aaa78793          	addi	a5,a5,-1366 # aaaaaaa <_extram_size+0x8aaaaaa>
800085bc:	cc3e                	sw	a5,24(sp)
        if (mfn < max_mfn) {
800085be:	5702                	lw	a4,32(sp)
800085c0:	47e2                	lw	a5,24(sp)
800085c2:	02f77f63          	bgeu	a4,a5,80008600 <.L36>
            scaled_num =  (PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * mfn;
800085c6:	5702                	lw	a4,32(sp)
800085c8:	87ba                	mv	a5,a4
800085ca:	0786                	slli	a5,a5,0x1
800085cc:	97ba                	add	a5,a5,a4
800085ce:	078e                	slli	a5,a5,0x3
800085d0:	c83e                	sw	a5,16(sp)
            scaled_denom = mfd / FREQ_1MHz;
800085d2:	4772                	lw	a4,28(sp)
800085d4:	431be7b7          	lui	a5,0x431be
800085d8:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
800085dc:	02f737b3          	mulhu	a5,a4,a5
800085e0:	83c9                	srli	a5,a5,0x12
800085e2:	ca3e                	sw	a5,20(sp)
            freq = PLLCTLV2_PLL_XTAL_FREQ * mfi + scaled_num / scaled_denom;
800085e4:	5712                	lw	a4,36(sp)
800085e6:	016e37b7          	lui	a5,0x16e3
800085ea:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
800085ee:	02f70733          	mul	a4,a4,a5
800085f2:	46c2                	lw	a3,16(sp)
800085f4:	47d2                	lw	a5,20(sp)
800085f6:	02f6d7b3          	divu	a5,a3,a5
800085fa:	97ba                	add	a5,a5,a4
800085fc:	d63e                	sw	a5,44(sp)
800085fe:	a095                	j	80008662 <.L34>

80008600 <.L36>:
        } else {
            shifted_mfn = mfn;
80008600:	5782                	lw	a5,32(sp)
80008602:	d43e                	sw	a5,40(sp)
            while (shifted_mfn > max_mfn) {
80008604:	a021                	j	8000860c <.L37>

80008606 <.L38>:
                shifted_mfn >>= 1;
80008606:	57a2                	lw	a5,40(sp)
80008608:	8385                	srli	a5,a5,0x1
8000860a:	d43e                	sw	a5,40(sp)

8000860c <.L37>:
            while (shifted_mfn > max_mfn) {
8000860c:	5722                	lw	a4,40(sp)
8000860e:	47e2                	lw	a5,24(sp)
80008610:	fee7ebe3          	bltu	a5,a4,80008606 <.L38>
            }
            scaled_denom = mfd / FREQ_1MHz;
80008614:	4772                	lw	a4,28(sp)
80008616:	431be7b7          	lui	a5,0x431be
8000861a:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
8000861e:	02f737b3          	mulhu	a5,a4,a5
80008622:	83c9                	srli	a5,a5,0x12
80008624:	ca3e                	sw	a5,20(sp)
            freq = PLLCTLV2_PLL_XTAL_FREQ * mfi + ((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * shifted_mfn) / scaled_denom +  ((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * (mfn - shifted_mfn)) / scaled_denom;
80008626:	5712                	lw	a4,36(sp)
80008628:	016e37b7          	lui	a5,0x16e3
8000862c:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80008630:	02f706b3          	mul	a3,a4,a5
80008634:	5722                	lw	a4,40(sp)
80008636:	87ba                	mv	a5,a4
80008638:	0786                	slli	a5,a5,0x1
8000863a:	97ba                	add	a5,a5,a4
8000863c:	078e                	slli	a5,a5,0x3
8000863e:	873e                	mv	a4,a5
80008640:	47d2                	lw	a5,20(sp)
80008642:	02f757b3          	divu	a5,a4,a5
80008646:	96be                	add	a3,a3,a5
80008648:	5702                	lw	a4,32(sp)
8000864a:	57a2                	lw	a5,40(sp)
8000864c:	8f1d                	sub	a4,a4,a5
8000864e:	87ba                	mv	a5,a4
80008650:	0786                	slli	a5,a5,0x1
80008652:	97ba                	add	a5,a5,a4
80008654:	078e                	slli	a5,a5,0x3
80008656:	873e                	mv	a4,a5
80008658:	47d2                	lw	a5,20(sp)
8000865a:	02f757b3          	divu	a5,a4,a5
8000865e:	97b6                	add	a5,a5,a3
80008660:	d63e                	sw	a5,44(sp)

80008662 <.L34>:
        }
    }
    return freq;
80008662:	57b2                	lw	a5,44(sp)
}
80008664:	853e                	mv	a0,a5
80008666:	50f2                	lw	ra,60(sp)
80008668:	6121                	addi	sp,sp,64
8000866a:	8082                	ret

Disassembly of section .text.pllctlv2_get_pll_postdiv_freq_in_hz:

8000866c <pllctlv2_get_pll_postdiv_freq_in_hz>:

uint32_t pllctlv2_get_pll_postdiv_freq_in_hz(PLLCTLV2_Type *ptr, pllctlv2_pll_t pll, pllctlv2_clk_t clk)
{
8000866c:	7179                	addi	sp,sp,-48
8000866e:	d606                	sw	ra,44(sp)
80008670:	c62a                	sw	a0,12(sp)
80008672:	87ae                	mv	a5,a1
80008674:	8732                	mv	a4,a2
80008676:	00f105a3          	sb	a5,11(sp)
8000867a:	87ba                	mv	a5,a4
8000867c:	00f10523          	sb	a5,10(sp)
    uint32_t postdiv_freq = 0;
80008680:	ce02                	sw	zero,28(sp)
    if ((ptr != NULL) && (pll < PLLCTL_SOC_PLL_MAX_COUNT)) {
80008682:	47b2                	lw	a5,12(sp)
80008684:	cba5                	beqz	a5,800086f4 <.L41>
80008686:	00b14703          	lbu	a4,11(sp)
8000868a:	4789                	li	a5,2
8000868c:	06e7e463          	bltu	a5,a4,800086f4 <.L41>

80008690 <.LBB4>:
        uint32_t postdiv = PLLCTLV2_PLL_DIV_DIV_GET(ptr->PLL[pll].DIV[clk]);
80008690:	00b14683          	lbu	a3,11(sp)
80008694:	00a14783          	lbu	a5,10(sp)
80008698:	4732                	lw	a4,12(sp)
8000869a:	0696                	slli	a3,a3,0x5
8000869c:	97b6                	add	a5,a5,a3
8000869e:	03078793          	addi	a5,a5,48
800086a2:	078a                	slli	a5,a5,0x2
800086a4:	97ba                	add	a5,a5,a4
800086a6:	439c                	lw	a5,0(a5)
800086a8:	03f7f793          	andi	a5,a5,63
800086ac:	cc3e                	sw	a5,24(sp)
        uint32_t pll_freq = pllctlv2_get_pll_freq_in_hz(ptr, pll);
800086ae:	00b14783          	lbu	a5,11(sp)
800086b2:	85be                	mv	a1,a5
800086b4:	4532                	lw	a0,12(sp)
800086b6:	35ad                	jal	80008520 <pllctlv2_get_pll_freq_in_hz>
800086b8:	ca2a                	sw	a0,20(sp)
        postdiv_freq = (uint32_t) (pll_freq / (100 + postdiv * 100 / 5U) * 100);
800086ba:	4762                	lw	a4,24(sp)
800086bc:	87ba                	mv	a5,a4
800086be:	078a                	slli	a5,a5,0x2
800086c0:	97ba                	add	a5,a5,a4
800086c2:	00279713          	slli	a4,a5,0x2
800086c6:	97ba                	add	a5,a5,a4
800086c8:	078a                	slli	a5,a5,0x2
800086ca:	873e                	mv	a4,a5
800086cc:	ccccd7b7          	lui	a5,0xccccd
800086d0:	ccd78793          	addi	a5,a5,-819 # cccccccd <__FLASH_segment_end__+0x4bcccccd>
800086d4:	02f737b3          	mulhu	a5,a4,a5
800086d8:	8389                	srli	a5,a5,0x2
800086da:	06478793          	addi	a5,a5,100
800086de:	4752                	lw	a4,20(sp)
800086e0:	02f75733          	divu	a4,a4,a5
800086e4:	87ba                	mv	a5,a4
800086e6:	078a                	slli	a5,a5,0x2
800086e8:	97ba                	add	a5,a5,a4
800086ea:	00279713          	slli	a4,a5,0x2
800086ee:	97ba                	add	a5,a5,a4
800086f0:	078a                	slli	a5,a5,0x2
800086f2:	ce3e                	sw	a5,28(sp)

800086f4 <.L41>:
    }

    return postdiv_freq;
800086f4:	47f2                	lw	a5,28(sp)
}
800086f6:	853e                	mv	a0,a5
800086f8:	50b2                	lw	ra,44(sp)
800086fa:	6145                	addi	sp,sp,48
800086fc:	8082                	ret

Disassembly of section .text.adc16_get_channel_default_config:

800086fe <adc16_get_channel_default_config>:

void adc16_get_channel_default_config(adc16_channel_config_t *config)
{
800086fe:	1141                	addi	sp,sp,-16
80008700:	c62a                	sw	a0,12(sp)
    config->ch                 = 0;
80008702:	47b2                	lw	a5,12(sp)
80008704:	00078023          	sb	zero,0(a5)
    config->sample_cycle       = 10;
80008708:	47b2                	lw	a5,12(sp)
8000870a:	4729                	li	a4,10
8000870c:	c798                	sw	a4,8(a5)
    config->sample_cycle_shift = 0;
8000870e:	47b2                	lw	a5,12(sp)
80008710:	000783a3          	sb	zero,7(a5)
    config->thshdh             = 0xffff;
80008714:	47b2                	lw	a5,12(sp)
80008716:	577d                	li	a4,-1
80008718:	00e79123          	sh	a4,2(a5)
    config->thshdl             = 0x0000;
8000871c:	47b2                	lw	a5,12(sp)
8000871e:	00079223          	sh	zero,4(a5)
    config->wdog_int_en        = false;
80008722:	47b2                	lw	a5,12(sp)
80008724:	00078323          	sb	zero,6(a5)
}
80008728:	0001                	nop
8000872a:	0141                	addi	sp,sp,16
8000872c:	8082                	ret

Disassembly of section .text.adc16_do_calibration:

8000872e <adc16_do_calibration>:

static hpm_stat_t adc16_do_calibration(ADC16_Type *ptr)
{
8000872e:	7155                	addi	sp,sp,-208
80008730:	c786                	sw	ra,204(sp)
80008732:	c62a                	sw	a0,12(sp)
    uint64_t param64;
    uint32_t param32;
    uint32_t temp;

    /* Get input clock divider */
    clk_div_temp = ADC16_CONV_CFG1_CLOCK_DIVIDER_GET(ptr->CONV_CFG1);
80008734:	4532                	lw	a0,12(sp)
80008736:	6585                	lui	a1,0x1
80008738:	95aa                	add	a1,a1,a0
8000873a:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
8000873e:	89bd                	andi	a1,a1,15
80008740:	db2e                	sw	a1,180(sp)

    /* Set input clock divider temporarily */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008742:	4532                	lw	a0,12(sp)
80008744:	6585                	lui	a1,0x1
80008746:	95aa                	add	a1,a1,a0
80008748:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
8000874c:	99c1                	andi	a1,a1,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
8000874e:	0015e513          	ori	a0,a1,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008752:	4332                	lw	t1,12(sp)
80008754:	6585                	lui	a1,0x1
80008756:	959a                	add	a1,a1,t1
80008758:	10a5a223          	sw	a0,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
8000875c:	4532                	lw	a0,12(sp)
8000875e:	6585                	lui	a1,0x1
80008760:	95aa                	add	a1,a1,a0
80008762:	2005a503          	lw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008766:	6585                	lui	a1,0x1
80008768:	8d4d                	or	a0,a0,a1
8000876a:	4332                	lw	t1,12(sp)
8000876c:	6585                	lui	a1,0x1
8000876e:	959a                	add	a1,a1,t1
80008770:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80008774:	df02                	sw	zero,188(sp)
80008776:	a811                	j	8000878a <.L4>

80008778 <.L5>:
        adc16_params[i] = 0;
80008778:	557a                	lw	a0,188(sp)
8000877a:	080c                	addi	a1,sp,16
8000877c:	050a                	slli	a0,a0,0x2
8000877e:	95aa                	add	a1,a1,a0
80008780:	0005a023          	sw	zero,0(a1)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80008784:	55fa                	lw	a1,188(sp)
80008786:	0585                	addi	a1,a1,1
80008788:	df2e                	sw	a1,188(sp)

8000878a <.L4>:
8000878a:	557a                	lw	a0,188(sp)
8000878c:	02100593          	li	a1,33
80008790:	fea5f4e3          	bgeu	a1,a0,80008778 <.L5>
    }

    /* Enable reg_en */
    /* Enable bandgap_en */
    ptr->ADC16_CONFIG0 |= ADC16_ADC16_CONFIG0_REG_EN_MASK
80008794:	4532                	lw	a0,12(sp)
80008796:	6585                	lui	a1,0x1
80008798:	95aa                	add	a1,a1,a0
8000879a:	4445a503          	lw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
8000879e:	018005b7          	lui	a1,0x1800
800087a2:	8d4d                	or	a0,a0,a1
800087a4:	4332                	lw	t1,12(sp)
800087a6:	6585                	lui	a1,0x1
800087a8:	959a                	add	a1,a1,t1
800087aa:	44a5a223          	sw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
                       |  ADC16_ADC16_CONFIG0_BANDGAP_EN_MASK;

    /* Set cal_avg_cfg for 32 loops */
    ptr->ADC16_CONFIG0 = (ptr->ADC16_CONFIG0 & ~ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK)
800087ae:	4532                	lw	a0,12(sp)
800087b0:	6585                	lui	a1,0x1
800087b2:	95aa                	add	a1,a1,a0
800087b4:	4445a503          	lw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
800087b8:	ff9005b7          	lui	a1,0xff900
800087bc:	15fd                	addi	a1,a1,-1 # ff8fffff <__AHB_SRAM_segment_end__+0xf6f7fff>
800087be:	8d6d                	and	a0,a0,a1
                       | ADC16_ADC16_CONFIG0_CAL_AVG_CFG_SET(5);
800087c0:	005005b7          	lui	a1,0x500
800087c4:	8d4d                	or	a0,a0,a1
    ptr->ADC16_CONFIG0 = (ptr->ADC16_CONFIG0 & ~ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK)
800087c6:	4332                	lw	t1,12(sp)
800087c8:	6585                	lui	a1,0x1
800087ca:	959a                	add	a1,a1,t1
800087cc:	44a5a223          	sw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>

    /* Enable ahb_en */
    ptr->ADC_CFG0 |= ADC16_ADC_CFG0_ADC_AHB_EN_MASK | (1 << 2);
800087d0:	4532                	lw	a0,12(sp)
800087d2:	6585                	lui	a1,0x1
800087d4:	95aa                	add	a1,a1,a0
800087d6:	1085a503          	lw	a0,264(a1) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>
800087da:	200005b7          	lui	a1,0x20000
800087de:	0591                	addi	a1,a1,4 # 20000004 <_extram_size+0x1e000004>
800087e0:	8d4d                	or	a0,a0,a1
800087e2:	4332                	lw	t1,12(sp)
800087e4:	6585                	lui	a1,0x1
800087e6:	959a                	add	a1,a1,t1
800087e8:	10a5a423          	sw	a0,264(a1) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
800087ec:	4532                	lw	a0,12(sp)
800087ee:	6585                	lui	a1,0x1
800087f0:	95aa                	add	a1,a1,a0
800087f2:	2005a503          	lw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
800087f6:	75fd                	lui	a1,0xfffff
800087f8:	15fd                	addi	a1,a1,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
800087fa:	8d6d                	and	a0,a0,a1
800087fc:	4332                	lw	t1,12(sp)
800087fe:	6585                	lui	a1,0x1
80008800:	959a                	add	a1,a1,t1
80008802:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008806:	4532                	lw	a0,12(sp)
80008808:	6585                	lui	a1,0x1
8000880a:	95aa                	add	a1,a1,a0
8000880c:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008810:	ff05f513          	andi	a0,a1,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
80008814:	55da                	lw	a1,180(sp)
80008816:	89bd                	andi	a1,a1,15
80008818:	8d4d                	or	a0,a0,a1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
8000881a:	4332                	lw	t1,12(sp)
8000881c:	6585                	lui	a1,0x1
8000881e:	959a                	add	a1,a1,t1
80008820:	10a5a223          	sw	a0,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    for (j = 0; j < 4; j++) {
80008824:	dd02                	sw	zero,184(sp)
80008826:	a841                	j	800088b6 <.L6>

80008828 <.L10>:
        /* Set startcal */
        ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_STARTCAL_MASK;
80008828:	4532                	lw	a0,12(sp)
8000882a:	6585                	lui	a1,0x1
8000882c:	95aa                	add	a1,a1,a0
8000882e:	2005a583          	lw	a1,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008832:	0045e513          	ori	a0,a1,4
80008836:	4332                	lw	t1,12(sp)
80008838:	6585                	lui	a1,0x1
8000883a:	959a                	add	a1,a1,t1
8000883c:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

        /* Clear startcal */
        ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_STARTCAL_MASK;
80008840:	4532                	lw	a0,12(sp)
80008842:	6585                	lui	a1,0x1
80008844:	95aa                	add	a1,a1,a0
80008846:	2005a583          	lw	a1,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
8000884a:	ffb5f513          	andi	a0,a1,-5
8000884e:	4332                	lw	t1,12(sp)
80008850:	6585                	lui	a1,0x1
80008852:	959a                	add	a1,a1,t1
80008854:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

        /* Polling calibration status */
        while (ADC16_ANA_STATUS_CALON_GET(ptr->ANA_STATUS)) {
80008858:	0001                	nop

8000885a <.L7>:
8000885a:	4532                	lw	a0,12(sp)
8000885c:	6585                	lui	a1,0x1
8000885e:	95aa                	add	a1,a1,a0
80008860:	2105a583          	lw	a1,528(a1) # 1210 <__NOR_CFG_OPTION_segment_size__+0x610>
80008864:	0805f593          	andi	a1,a1,128
80008868:	f9ed                	bnez	a1,8000885a <.L7>
        }

        /* Read parameters */
        for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
8000886a:	df02                	sw	zero,188(sp)
8000886c:	a82d                	j	800088a6 <.L8>

8000886e <.L9>:
            adc16_params[i] += ADC16_ADC16_PARAMS_PARAM_VAL_GET(ptr->ADC16_PARAMS[i]);
8000886e:	4532                	lw	a0,12(sp)
80008870:	537a                	lw	t1,188(sp)
80008872:	6585                	lui	a1,0x1
80008874:	a0058593          	addi	a1,a1,-1536 # a00 <__ILM_segment_used_end__+0x472>
80008878:	959a                	add	a1,a1,t1
8000887a:	0586                	slli	a1,a1,0x1
8000887c:	95aa                	add	a1,a1,a0
8000887e:	0005d583          	lhu	a1,0(a1)
80008882:	0805c5b3          	zext.h	a1,a1
80008886:	832e                	mv	t1,a1
80008888:	557a                	lw	a0,188(sp)
8000888a:	080c                	addi	a1,sp,16
8000888c:	050a                	slli	a0,a0,0x2
8000888e:	95aa                	add	a1,a1,a0
80008890:	418c                	lw	a1,0(a1)
80008892:	00b30533          	add	a0,t1,a1
80008896:	537a                	lw	t1,188(sp)
80008898:	080c                	addi	a1,sp,16
8000889a:	030a                	slli	t1,t1,0x2
8000889c:	959a                	add	a1,a1,t1
8000889e:	c188                	sw	a0,0(a1)
        for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
800088a0:	55fa                	lw	a1,188(sp)
800088a2:	0585                	addi	a1,a1,1
800088a4:	df2e                	sw	a1,188(sp)

800088a6 <.L8>:
800088a6:	557a                	lw	a0,188(sp)
800088a8:	02100593          	li	a1,33
800088ac:	fca5f1e3          	bgeu	a1,a0,8000886e <.L9>
    for (j = 0; j < 4; j++) {
800088b0:	55ea                	lw	a1,184(sp)
800088b2:	0585                	addi	a1,a1,1
800088b4:	dd2e                	sw	a1,184(sp)

800088b6 <.L6>:
800088b6:	556a                	lw	a0,184(sp)
800088b8:	458d                	li	a1,3
800088ba:	f6a5f7e3          	bgeu	a1,a0,80008828 <.L10>
        }
    }

    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] -= 0x800;
800088be:	45da                	lw	a1,148(sp)
800088c0:	80058593          	addi	a1,a1,-2048
800088c4:	cb2e                	sw	a1,148(sp)
    param01 = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] - adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33];
800088c6:	454a                	lw	a0,144(sp)
800088c8:	45da                	lw	a1,148(sp)
800088ca:	40b505b3          	sub	a1,a0,a1
800088ce:	d92e                	sw	a1,176(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] -
800088d0:	4542                	lw	a0,16(sp)
                                                    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33];
800088d2:	45da                	lw	a1,148(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] -
800088d4:	40b505b3          	sub	a1,a0,a1
800088d8:	c92e                	sw	a1,144(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] = 0;
800088da:	c802                	sw	zero,16(sp)

    for (i = 1; i < ADC16_SOC_PARAMS_LEN - 2; i++) {
800088dc:	4585                	li	a1,1
800088de:	df2e                	sw	a1,188(sp)
800088e0:	a815                	j	80008914 <.L11>

800088e2 <.L12>:
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
800088e2:	454a                	lw	a0,144(sp)
800088e4:	537a                	lw	t1,188(sp)
800088e6:	080c                	addi	a1,sp,16
800088e8:	030a                	slli	t1,t1,0x2
800088ea:	959a                	add	a1,a1,t1
800088ec:	418c                	lw	a1,0(a1)
800088ee:	952e                	add	a0,a0,a1
                          adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] + adc16_params[i - 1];
800088f0:	45da                	lw	a1,148(sp)
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
800088f2:	8d0d                	sub	a0,a0,a1
                          adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] + adc16_params[i - 1];
800088f4:	55fa                	lw	a1,188(sp)
800088f6:	fff58313          	addi	t1,a1,-1
800088fa:	080c                	addi	a1,sp,16
800088fc:	030a                	slli	t1,t1,0x2
800088fe:	959a                	add	a1,a1,t1
80008900:	418c                	lw	a1,0(a1)
80008902:	952e                	add	a0,a0,a1
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
80008904:	537a                	lw	t1,188(sp)
80008906:	080c                	addi	a1,sp,16
80008908:	030a                	slli	t1,t1,0x2
8000890a:	959a                	add	a1,a1,t1
8000890c:	c188                	sw	a0,0(a1)
    for (i = 1; i < ADC16_SOC_PARAMS_LEN - 2; i++) {
8000890e:	55fa                	lw	a1,188(sp)
80008910:	0585                	addi	a1,a1,1
80008912:	df2e                	sw	a1,188(sp)

80008914 <.L11>:
80008914:	557a                	lw	a0,188(sp)
80008916:	45fd                	li	a1,31
80008918:	fca5f5e3          	bgeu	a1,a0,800088e2 <.L12>
    }

    param02 = (param01 + adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA31] + adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32]) >> 6;
8000891c:	453a                	lw	a0,140(sp)
8000891e:	55ca                	lw	a1,176(sp)
80008920:	952e                	add	a0,a0,a1
80008922:	45ca                	lw	a1,144(sp)
80008924:	95aa                	add	a1,a1,a0
80008926:	8199                	srli	a1,a1,0x6
80008928:	d72e                	sw	a1,172(sp)
    param64 = 0x10000ll * param02;
8000892a:	55ba                	lw	a1,172(sp)
8000892c:	862e                	mv	a2,a1
8000892e:	4681                	li	a3,0
80008930:	01065593          	srli	a1,a2,0x10
80008934:	01069793          	slli	a5,a3,0x10
80008938:	8fcd                	or	a5,a5,a1
8000893a:	01061713          	slli	a4,a2,0x10
8000893e:	d13a                	sw	a4,160(sp)
80008940:	d33e                	sw	a5,164(sp)
    param64 = param64 / (0x20000 - param02 / 2);
80008942:	57ba                	lw	a5,172(sp)
80008944:	8385                	srli	a5,a5,0x1
80008946:	00020737          	lui	a4,0x20
8000894a:	40f707b3          	sub	a5,a4,a5
8000894e:	883e                	mv	a6,a5
80008950:	4881                	li	a7,0
80008952:	8642                	mv	a2,a6
80008954:	86c6                	mv	a3,a7
80008956:	550a                	lw	a0,160(sp)
80008958:	559a                	lw	a1,164(sp)
8000895a:	1cf000ef          	jal	80009328 <__udivdi3>
8000895e:	872a                	mv	a4,a0
80008960:	87ae                	mv	a5,a1
80008962:	d13a                	sw	a4,160(sp)
80008964:	d33e                	sw	a5,164(sp)
    param32 = (uint32_t)param64;
80008966:	578a                	lw	a5,160(sp)
80008968:	cf3e                	sw	a5,156(sp)

    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
8000896a:	df02                	sw	zero,188(sp)
8000896c:	a005                	j	8000898c <.L13>

8000896e <.L14>:
        adc16_params[i] >>= 6;
8000896e:	577a                	lw	a4,188(sp)
80008970:	081c                	addi	a5,sp,16
80008972:	070a                	slli	a4,a4,0x2
80008974:	97ba                	add	a5,a5,a4
80008976:	439c                	lw	a5,0(a5)
80008978:	0067d713          	srli	a4,a5,0x6
8000897c:	56fa                	lw	a3,188(sp)
8000897e:	081c                	addi	a5,sp,16
80008980:	068a                	slli	a3,a3,0x2
80008982:	97b6                	add	a5,a5,a3
80008984:	c398                	sw	a4,0(a5)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80008986:	57fa                	lw	a5,188(sp)
80008988:	0785                	addi	a5,a5,1
8000898a:	df3e                	sw	a5,188(sp)

8000898c <.L13>:
8000898c:	577a                	lw	a4,188(sp)
8000898e:	02100793          	li	a5,33
80008992:	fce7fee3          	bgeu	a5,a4,8000896e <.L14>
    }

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008996:	4732                	lw	a4,12(sp)
80008998:	6785                	lui	a5,0x1
8000899a:	97ba                	add	a5,a5,a4
8000899c:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
800089a0:	6785                	lui	a5,0x1
800089a2:	8f5d                	or	a4,a4,a5
800089a4:	46b2                	lw	a3,12(sp)
800089a6:	6785                	lui	a5,0x1
800089a8:	97b6                	add	a5,a5,a3
800089aa:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
800089ae:	4732                	lw	a4,12(sp)
800089b0:	6785                	lui	a5,0x1
800089b2:	97ba                	add	a5,a5,a4
800089b4:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
800089b8:	9bc1                	andi	a5,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
800089ba:	0017e713          	ori	a4,a5,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
800089be:	46b2                	lw	a3,12(sp)
800089c0:	6785                	lui	a5,0x1
800089c2:	97b6                	add	a5,a5,a3
800089c4:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Write parameters */
    for (i = 0; i < ADC16_SOC_PARAMS_LEN ; i++) {
800089c8:	df02                	sw	zero,188(sp)
800089ca:	a02d                	j	800089f4 <.L15>

800089cc <.L16>:
        ptr->ADC16_PARAMS[i] = (uint16_t)(adc16_params[i]);
800089cc:	577a                	lw	a4,188(sp)
800089ce:	081c                	addi	a5,sp,16
800089d0:	070a                	slli	a4,a4,0x2
800089d2:	97ba                	add	a5,a5,a4
800089d4:	439c                	lw	a5,0(a5)
800089d6:	0807c733          	zext.h	a4,a5
800089da:	46b2                	lw	a3,12(sp)
800089dc:	567a                	lw	a2,188(sp)
800089de:	6785                	lui	a5,0x1
800089e0:	a0078793          	addi	a5,a5,-1536 # a00 <__ILM_segment_used_end__+0x472>
800089e4:	97b2                	add	a5,a5,a2
800089e6:	0786                	slli	a5,a5,0x1
800089e8:	97b6                	add	a5,a5,a3
800089ea:	00e79023          	sh	a4,0(a5)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN ; i++) {
800089ee:	57fa                	lw	a5,188(sp)
800089f0:	0785                	addi	a5,a5,1
800089f2:	df3e                	sw	a5,188(sp)

800089f4 <.L15>:
800089f4:	577a                	lw	a4,188(sp)
800089f6:	02100793          	li	a5,33
800089fa:	fce7f9e3          	bgeu	a5,a4,800089cc <.L16>
    }

    /* Set ADC16 Config0 */
    temp = ptr->ADC16_CONFIG0;
800089fe:	4732                	lw	a4,12(sp)
80008a00:	6785                	lui	a5,0x1
80008a02:	97ba                	add	a5,a5,a4
80008a04:	4447a783          	lw	a5,1092(a5) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
80008a08:	cd3e                	sw	a5,152(sp)

    temp &= ~(ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK | ADC16_ADC16_CONFIG0_CONV_PARAM_MASK);
80008a0a:	476a                	lw	a4,152(sp)
80008a0c:	ff8fc7b7          	lui	a5,0xff8fc
80008a10:	8ff9                	and	a5,a5,a4
80008a12:	cd3e                	sw	a5,152(sp)

    temp |= ADC16_ADC16_CONFIG0_REG_EN_MASK
         |  ADC16_ADC16_CONFIG0_BANDGAP_EN_MASK
         |  ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK
         |  ADC16_ADC16_CONFIG0_CONV_PARAM_SET(param32);
80008a14:	477a                	lw	a4,156(sp)
80008a16:	6791                	lui	a5,0x4
80008a18:	17fd                	addi	a5,a5,-1 # 3fff <__BOOT_HEADER_segment_size__+0x1fff>
80008a1a:	8f7d                	and	a4,a4,a5
    temp |= ADC16_ADC16_CONFIG0_REG_EN_MASK
80008a1c:	47ea                	lw	a5,152(sp)
80008a1e:	8f5d                	or	a4,a4,a5
80008a20:	01f007b7          	lui	a5,0x1f00
80008a24:	8fd9                	or	a5,a5,a4
80008a26:	cd3e                	sw	a5,152(sp)

    ptr->ADC16_CONFIG0 = temp;
80008a28:	4732                	lw	a4,12(sp)
80008a2a:	6785                	lui	a5,0x1
80008a2c:	97ba                	add	a5,a5,a4
80008a2e:	476a                	lw	a4,152(sp)
80008a30:	44e7a223          	sw	a4,1092(a5) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008a34:	4732                	lw	a4,12(sp)
80008a36:	6785                	lui	a5,0x1
80008a38:	97ba                	add	a5,a5,a4
80008a3a:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008a3e:	ff07f713          	andi	a4,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
80008a42:	57da                	lw	a5,180(sp)
80008a44:	8bbd                	andi	a5,a5,15
80008a46:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008a48:	46b2                	lw	a3,12(sp)
80008a4a:	6785                	lui	a5,0x1
80008a4c:	97b6                	add	a5,a5,a3
80008a4e:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008a52:	4732                	lw	a4,12(sp)
80008a54:	6785                	lui	a5,0x1
80008a56:	97ba                	add	a5,a5,a4
80008a58:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008a5c:	77fd                	lui	a5,0xfffff
80008a5e:	17fd                	addi	a5,a5,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
80008a60:	8f7d                	and	a4,a4,a5
80008a62:	46b2                	lw	a3,12(sp)
80008a64:	6785                	lui	a5,0x1
80008a66:	97b6                	add	a5,a5,a3
80008a68:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    return status_success;
80008a6c:	4781                	li	a5,0
}
80008a6e:	853e                	mv	a0,a5
80008a70:	40be                	lw	ra,204(sp)
80008a72:	6169                	addi	sp,sp,208
80008a74:	8082                	ret

Disassembly of section .text.adc16_init:

80008a76 <adc16_init>:

    return status_success;
}

hpm_stat_t adc16_init(ADC16_Type *ptr, adc16_config_t *config)
{
80008a76:	7179                	addi	sp,sp,-48
80008a78:	d606                	sw	ra,44(sp)
80008a7a:	c62a                	sw	a0,12(sp)
80008a7c:	c42e                	sw	a1,8(sp)
    uint32_t clk_div_temp;

    /* Set convert clock number and clock period */
    if (config->adc_clk_div - 1 > ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)  {
80008a7e:	47a2                	lw	a5,8(sp)
80008a80:	43dc                	lw	a5,4(a5)
80008a82:	fff78713          	addi	a4,a5,-1
80008a86:	47bd                	li	a5,15
80008a88:	00e7f463          	bgeu	a5,a4,80008a90 <.L21>
        return status_invalid_argument;
80008a8c:	4789                	li	a5,2
80008a8e:	a21d                	j	80008bb4 <.L22>

80008a90 <.L21>:
    }

    /* Set ADC minimum conversion cycle and ADC clock divider */
    ptr->CONV_CFG1 = ADC16_CONV_CFG1_CONVERT_CLOCK_NUMBER_SET(config->res)
80008a90:	47a2                	lw	a5,8(sp)
80008a92:	0007c783          	lbu	a5,0(a5)
80008a96:	0792                	slli	a5,a5,0x4
80008a98:	1f07f713          	andi	a4,a5,496
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(config->adc_clk_div - 1);
80008a9c:	47a2                	lw	a5,8(sp)
80008a9e:	43dc                	lw	a5,4(a5)
80008aa0:	17fd                	addi	a5,a5,-1
80008aa2:	8bbd                	andi	a5,a5,15
80008aa4:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = ADC16_CONV_CFG1_CONVERT_CLOCK_NUMBER_SET(config->res)
80008aa6:	46b2                	lw	a3,12(sp)
80008aa8:	6785                	lui	a5,0x1
80008aaa:	97b6                	add	a5,a5,a3
80008aac:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Set ahb_en */
    /* Set the duration of the conversion */
    ptr->ADC_CFG0 = ADC16_ADC_CFG0_SEL_SYNC_AHB_SET(config->sel_sync_ahb)
80008ab0:	47a2                	lw	a5,8(sp)
80008ab2:	00a7c783          	lbu	a5,10(a5)
80008ab6:	01f79713          	slli	a4,a5,0x1f
                  | ADC16_ADC_CFG0_ADC_AHB_EN_SET(config->adc_ahb_en)
80008aba:	47a2                	lw	a5,8(sp)
80008abc:	00b7c783          	lbu	a5,11(a5)
80008ac0:	01d79693          	slli	a3,a5,0x1d
80008ac4:	200007b7          	lui	a5,0x20000
80008ac8:	8ff5                	and	a5,a5,a3
80008aca:	8fd9                	or	a5,a5,a4
                  | ADC16_ADC_CFG0_PORT3_REALTIME_SET(config->port3_realtime);
80008acc:	4722                	lw	a4,8(sp)
80008ace:	00874703          	lbu	a4,8(a4) # 20008 <__AHB_SRAM_segment_size__+0x18008>
80008ad2:	8f5d                	or	a4,a4,a5
    ptr->ADC_CFG0 = ADC16_ADC_CFG0_SEL_SYNC_AHB_SET(config->sel_sync_ahb)
80008ad4:	46b2                	lw	a3,12(sp)
80008ad6:	6785                	lui	a5,0x1
80008ad8:	97b6                	add	a5,a5,a3
80008ada:	10e7a423          	sw	a4,264(a5) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>

    /* Set wait_dis */
    ptr->BUF_CFG0 = ADC16_BUF_CFG0_WAIT_DIS_SET(config->wait_dis);
80008ade:	47a2                	lw	a5,8(sp)
80008ae0:	0097c783          	lbu	a5,9(a5)
80008ae4:	873e                	mv	a4,a5
80008ae6:	47b2                	lw	a5,12(sp)
80008ae8:	50e7a023          	sw	a4,1280(a5)

    /* Get input clock divider */
    clk_div_temp = ADC16_CONV_CFG1_CLOCK_DIVIDER_GET(ptr->CONV_CFG1);
80008aec:	4732                	lw	a4,12(sp)
80008aee:	6785                	lui	a5,0x1
80008af0:	97ba                	add	a5,a5,a4
80008af2:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008af6:	8bbd                	andi	a5,a5,15
80008af8:	ce3e                	sw	a5,28(sp)

    /* Set input clock divider temporarily */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008afa:	4732                	lw	a4,12(sp)
80008afc:	6785                	lui	a5,0x1
80008afe:	97ba                	add	a5,a5,a4
80008b00:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008b04:	9bc1                	andi	a5,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
80008b06:	0017e713          	ori	a4,a5,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008b0a:	46b2                	lw	a3,12(sp)
80008b0c:	6785                	lui	a5,0x1
80008b0e:	97b6                	add	a5,a5,a3
80008b10:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008b14:	4732                	lw	a4,12(sp)
80008b16:	6785                	lui	a5,0x1
80008b18:	97ba                	add	a5,a5,a4
80008b1a:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008b1e:	6785                	lui	a5,0x1
80008b20:	8f5d                	or	a4,a4,a5
80008b22:	46b2                	lw	a3,12(sp)
80008b24:	6785                	lui	a5,0x1
80008b26:	97b6                	add	a5,a5,a3
80008b28:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Set end count */
    ptr->ADC16_CONFIG1 &= ~ADC16_ADC16_CONFIG1_COV_END_CNT_MASK;
80008b2c:	4732                	lw	a4,12(sp)
80008b2e:	6785                	lui	a5,0x1
80008b30:	97ba                	add	a5,a5,a4
80008b32:	4607a703          	lw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
80008b36:	77f9                	lui	a5,0xffffe
80008b38:	0ff78793          	addi	a5,a5,255 # ffffe0ff <__AHB_SRAM_segment_end__+0xfdf60ff>
80008b3c:	8f7d                	and	a4,a4,a5
80008b3e:	46b2                	lw	a3,12(sp)
80008b40:	6785                	lui	a5,0x1
80008b42:	97b6                	add	a5,a5,a3
80008b44:	46e7a023          	sw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
    ptr->ADC16_CONFIG1 |= ADC16_ADC16_CONFIG1_COV_END_CNT_SET(ADC16_SOC_MAX_CONV_CLK_NUM - config->res + 1);
80008b48:	4732                	lw	a4,12(sp)
80008b4a:	6785                	lui	a5,0x1
80008b4c:	97ba                	add	a5,a5,a4
80008b4e:	4607a703          	lw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
80008b52:	47a2                	lw	a5,8(sp)
80008b54:	0007c783          	lbu	a5,0(a5)
80008b58:	86be                	mv	a3,a5
80008b5a:	47d9                	li	a5,22
80008b5c:	8f95                	sub	a5,a5,a3
80008b5e:	00879693          	slli	a3,a5,0x8
80008b62:	6789                	lui	a5,0x2
80008b64:	f0078793          	addi	a5,a5,-256 # 1f00 <__NOR_CFG_OPTION_segment_size__+0x1300>
80008b68:	8ff5                	and	a5,a5,a3
80008b6a:	8f5d                	or	a4,a4,a5
80008b6c:	46b2                	lw	a3,12(sp)
80008b6e:	6785                	lui	a5,0x1
80008b70:	97b6                	add	a5,a5,a3
80008b72:	46e7a023          	sw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008b76:	4732                	lw	a4,12(sp)
80008b78:	6785                	lui	a5,0x1
80008b7a:	97ba                	add	a5,a5,a4
80008b7c:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008b80:	77fd                	lui	a5,0xfffff
80008b82:	17fd                	addi	a5,a5,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
80008b84:	8f7d                	and	a4,a4,a5
80008b86:	46b2                	lw	a3,12(sp)
80008b88:	6785                	lui	a5,0x1
80008b8a:	97b6                	add	a5,a5,a3
80008b8c:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008b90:	4732                	lw	a4,12(sp)
80008b92:	6785                	lui	a5,0x1
80008b94:	97ba                	add	a5,a5,a4
80008b96:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008b9a:	ff07f713          	andi	a4,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
80008b9e:	47f2                	lw	a5,28(sp)
80008ba0:	8bbd                	andi	a5,a5,15
80008ba2:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008ba4:	46b2                	lw	a3,12(sp)
80008ba6:	6785                	lui	a5,0x1
80008ba8:	97b6                	add	a5,a5,a3
80008baa:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Do a calibration */
    adc16_do_calibration(ptr);
80008bae:	4532                	lw	a0,12(sp)
80008bb0:	3ebd                	jal	8000872e <adc16_do_calibration>

    return status_success;
80008bb2:	4781                	li	a5,0

80008bb4 <.L22>:
}
80008bb4:	853e                	mv	a0,a5
80008bb6:	50b2                	lw	ra,44(sp)
80008bb8:	6145                	addi	sp,sp,48
80008bba:	8082                	ret

Disassembly of section .text.adc16_init_channel:

80008bbc <adc16_init_channel>:

hpm_stat_t adc16_init_channel(ADC16_Type *ptr, adc16_channel_config_t *config)
{
80008bbc:	1141                	addi	sp,sp,-16
80008bbe:	c62a                	sw	a0,12(sp)
80008bc0:	c42e                	sw	a1,8(sp)
    /* Check the specified channel number */
    if (ADC16_IS_CHANNEL_INVALID(config->ch)) {
80008bc2:	47a2                	lw	a5,8(sp)
80008bc4:	0007c703          	lbu	a4,0(a5)
80008bc8:	47bd                	li	a5,15
80008bca:	00e7f463          	bgeu	a5,a4,80008bd2 <.L24>
        return status_invalid_argument;
80008bce:	4789                	li	a5,2
80008bd0:	a849                	j	80008c62 <.L25>

80008bd2 <.L24>:
    }

    /* Check sample cycle */
    if (ADC16_IS_CHANNEL_SAMPLE_CYCLE_INVALID(config->sample_cycle)) {
80008bd2:	47a2                	lw	a5,8(sp)
80008bd4:	479c                	lw	a5,8(a5)
80008bd6:	e399                	bnez	a5,80008bdc <.L26>
        return status_invalid_argument;
80008bd8:	4789                	li	a5,2
80008bda:	a061                	j	80008c62 <.L25>

80008bdc <.L26>:
    }

    /* Set warning threshold */
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
80008bdc:	47a2                	lw	a5,8(sp)
80008bde:	0027d783          	lhu	a5,2(a5)
80008be2:	07c2                	slli	a5,a5,0x10
                                           | ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDL_SET(config->thshdl);
80008be4:	4722                	lw	a4,8(sp)
80008be6:	00475703          	lhu	a4,4(a4)
80008bea:	86ba                	mv	a3,a4
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
80008bec:	4722                	lw	a4,8(sp)
80008bee:	00074703          	lbu	a4,0(a4)
80008bf2:	863a                	mv	a2,a4
                                           | ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDL_SET(config->thshdl);
80008bf4:	00d7e733          	or	a4,a5,a3
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
80008bf8:	46b2                	lw	a3,12(sp)
80008bfa:	0c060793          	addi	a5,a2,192
80008bfe:	0792                	slli	a5,a5,0x4
80008c00:	97b6                	add	a5,a5,a3
80008c02:	c3d8                	sw	a4,4(a5)

    /* Set ADC sample cycles multiple */
    /* Set ADC sample cycles */
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
80008c04:	47a2                	lw	a5,8(sp)
80008c06:	0077c783          	lbu	a5,7(a5)
80008c0a:	00979713          	slli	a4,a5,0x9
80008c0e:	6785                	lui	a5,0x1
80008c10:	e0078793          	addi	a5,a5,-512 # e00 <__NOR_CFG_OPTION_segment_size__+0x200>
80008c14:	8f7d                	and	a4,a4,a5
                                | ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SET(config->sample_cycle);
80008c16:	47a2                	lw	a5,8(sp)
80008c18:	479c                	lw	a5,8(a5)
80008c1a:	1ff7f793          	andi	a5,a5,511
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
80008c1e:	46a2                	lw	a3,8(sp)
80008c20:	0006c683          	lbu	a3,0(a3)
80008c24:	8636                	mv	a2,a3
                                | ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SET(config->sample_cycle);
80008c26:	8f5d                	or	a4,a4,a5
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
80008c28:	46b2                	lw	a3,12(sp)
80008c2a:	40060793          	addi	a5,a2,1024
80008c2e:	078a                	slli	a5,a5,0x2
80008c30:	97b6                	add	a5,a5,a3
80008c32:	c398                	sw	a4,0(a5)

    /* Enable watchdog interrupt */
    if (config->wdog_int_en) {
80008c34:	47a2                	lw	a5,8(sp)
80008c36:	0067c783          	lbu	a5,6(a5)
80008c3a:	c39d                	beqz	a5,80008c60 <.L27>
        ptr->INT_EN |= 1 << config->ch;
80008c3c:	4732                	lw	a4,12(sp)
80008c3e:	6785                	lui	a5,0x1
80008c40:	97ba                	add	a5,a5,a4
80008c42:	1147a783          	lw	a5,276(a5) # 1114 <__NOR_CFG_OPTION_segment_size__+0x514>
80008c46:	4722                	lw	a4,8(sp)
80008c48:	00074703          	lbu	a4,0(a4)
80008c4c:	86ba                	mv	a3,a4
80008c4e:	4705                	li	a4,1
80008c50:	00d71733          	sll	a4,a4,a3
80008c54:	8f5d                	or	a4,a4,a5
80008c56:	46b2                	lw	a3,12(sp)
80008c58:	6785                	lui	a5,0x1
80008c5a:	97b6                	add	a5,a5,a3
80008c5c:	10e7aa23          	sw	a4,276(a5) # 1114 <__NOR_CFG_OPTION_segment_size__+0x514>

80008c60 <.L27>:
    }

    return status_success;
80008c60:	4781                	li	a5,0

80008c62 <.L25>:
}
80008c62:	853e                	mv	a0,a5
80008c64:	0141                	addi	sp,sp,16
80008c66:	8082                	ret

Disassembly of section .text.adc16_set_pmt_config:

80008c68 <adc16_set_pmt_config>:

    return status_success;
}

hpm_stat_t adc16_set_pmt_config(ADC16_Type *ptr, adc16_pmt_config_t *config)
{
80008c68:	1101                	addi	sp,sp,-32
80008c6a:	c62a                	sw	a0,12(sp)
80008c6c:	c42e                	sw	a1,8(sp)
    uint32_t temp = 0;
80008c6e:	ce02                	sw	zero,28(sp)

    /* Check the specified trigger length */
    if (ADC16_IS_TRIG_LEN_INVLAID(config->trig_len)) {
80008c70:	47a2                	lw	a5,8(sp)
80008c72:	0097c703          	lbu	a4,9(a5)
80008c76:	4791                	li	a5,4
80008c78:	00e7f463          	bgeu	a5,a4,80008c80 <.L60>
        return status_invalid_argument;
80008c7c:	4789                	li	a5,2
80008c7e:	a851                	j	80008d12 <.L61>

80008c80 <.L60>:
    }

    /* Check the trigger channel */
    if (ADC16_IS_TRIG_CH_INVLAID(config->trig_ch)) {
80008c80:	47a2                	lw	a5,8(sp)
80008c82:	0087c703          	lbu	a4,8(a5)
80008c86:	47ad                	li	a5,11
80008c88:	00e7f463          	bgeu	a5,a4,80008c90 <.L62>
        return status_invalid_argument;
80008c8c:	4789                	li	a5,2
80008c8e:	a051                	j	80008d12 <.L61>

80008c90 <.L62>:
    }

    temp |= ADC16_CONFIG_TRIG_LEN_SET(config->trig_len - 1);
80008c90:	47a2                	lw	a5,8(sp)
80008c92:	0097c783          	lbu	a5,9(a5)
80008c96:	17fd                	addi	a5,a5,-1
80008c98:	07fa                	slli	a5,a5,0x1e
80008c9a:	4772                	lw	a4,28(sp)
80008c9c:	8fd9                	or	a5,a5,a4
80008c9e:	ce3e                	sw	a5,28(sp)

80008ca0 <.LBB3>:

    for (int i = 0; i < config->trig_len; i++) {
80008ca0:	cc02                	sw	zero,24(sp)
80008ca2:	a881                	j	80008cf2 <.L63>

80008ca4 <.L65>:
        if (ADC16_IS_CHANNEL_INVALID(config->adc_ch[i])) {
80008ca4:	4722                	lw	a4,8(sp)
80008ca6:	47e2                	lw	a5,24(sp)
80008ca8:	97ba                	add	a5,a5,a4
80008caa:	0047c703          	lbu	a4,4(a5)
80008cae:	47bd                	li	a5,15
80008cb0:	00e7f463          	bgeu	a5,a4,80008cb8 <.L64>
            return status_invalid_argument;
80008cb4:	4789                	li	a5,2
80008cb6:	a8b1                	j	80008d12 <.L61>

80008cb8 <.L64>:
        }

        temp |= config->inten[i] << (ADC16_CONFIG_INTEN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE)
80008cb8:	4722                	lw	a4,8(sp)
80008cba:	47e2                	lw	a5,24(sp)
80008cbc:	97ba                	add	a5,a5,a4
80008cbe:	0007c783          	lbu	a5,0(a5)
80008cc2:	873e                	mv	a4,a5
80008cc4:	47e2                	lw	a5,24(sp)
80008cc6:	078e                	slli	a5,a5,0x3
80008cc8:	0795                	addi	a5,a5,5
80008cca:	00f71733          	sll	a4,a4,a5
             |  config->adc_ch[i] << (ADC16_CONFIG_CHAN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE);
80008cce:	46a2                	lw	a3,8(sp)
80008cd0:	47e2                	lw	a5,24(sp)
80008cd2:	97b6                	add	a5,a5,a3
80008cd4:	0047c783          	lbu	a5,4(a5)
80008cd8:	86be                	mv	a3,a5
80008cda:	47e2                	lw	a5,24(sp)
80008cdc:	078e                	slli	a5,a5,0x3
80008cde:	00f697b3          	sll	a5,a3,a5
80008ce2:	8fd9                	or	a5,a5,a4
80008ce4:	873e                	mv	a4,a5
        temp |= config->inten[i] << (ADC16_CONFIG_INTEN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE)
80008ce6:	47f2                	lw	a5,28(sp)
80008ce8:	8fd9                	or	a5,a5,a4
80008cea:	ce3e                	sw	a5,28(sp)
    for (int i = 0; i < config->trig_len; i++) {
80008cec:	47e2                	lw	a5,24(sp)
80008cee:	0785                	addi	a5,a5,1
80008cf0:	cc3e                	sw	a5,24(sp)

80008cf2 <.L63>:
80008cf2:	47a2                	lw	a5,8(sp)
80008cf4:	0097c783          	lbu	a5,9(a5)
80008cf8:	873e                	mv	a4,a5
80008cfa:	47e2                	lw	a5,24(sp)
80008cfc:	fae7c4e3          	blt	a5,a4,80008ca4 <.L65>

80008d00 <.LBE3>:
    }

    ptr->CONFIG[config->trig_ch] = temp;
80008d00:	47a2                	lw	a5,8(sp)
80008d02:	0087c783          	lbu	a5,8(a5)
80008d06:	4732                	lw	a4,12(sp)
80008d08:	078a                	slli	a5,a5,0x2
80008d0a:	97ba                	add	a5,a5,a4
80008d0c:	4772                	lw	a4,28(sp)
80008d0e:	c398                	sw	a4,0(a5)

    return status_success;
80008d10:	4781                	li	a5,0

80008d12 <.L61>:
}
80008d12:	853e                	mv	a0,a5
80008d14:	6105                	addi	sp,sp,32
80008d16:	8082                	ret

Disassembly of section .text.adc16_enable_pmt_queue:

80008d18 <adc16_enable_pmt_queue>:
    return status_success;
#endif
}

hpm_stat_t adc16_enable_pmt_queue(ADC16_Type *ptr, uint8_t trig_ch)
{
80008d18:	1141                	addi	sp,sp,-16
80008d1a:	c62a                	sw	a0,12(sp)
80008d1c:	87ae                	mv	a5,a1
80008d1e:	00f105a3          	sb	a5,11(sp)
    (void) ptr;
    /* Check the specified trigger channel */
    if (ADC16_IS_TRIG_CH_INVLAID(trig_ch)) {
80008d22:	00b14703          	lbu	a4,11(sp)
80008d26:	47ad                	li	a5,11
80008d28:	00e7f463          	bgeu	a5,a4,80008d30 <.L70>
        return status_invalid_argument;
80008d2c:	4789                	li	a5,2
80008d2e:	a005                	j	80008d4e <.L71>

80008d30 <.L70>:
    }

#if defined(ADC_SOC_PREEMPT_ENABLE_CTRL_SUPPORT) && ADC_SOC_PREEMPT_ENABLE_CTRL_SUPPORT
    /* Set queue enable control */
    ptr->CONFIG[trig_ch] |= ADC16_CONFIG_QUEUE_EN_MASK;
80008d30:	00b14783          	lbu	a5,11(sp)
80008d34:	4732                	lw	a4,12(sp)
80008d36:	078a                	slli	a5,a5,0x2
80008d38:	97ba                	add	a5,a5,a4
80008d3a:	4398                	lw	a4,0(a5)
80008d3c:	00b14783          	lbu	a5,11(sp)
80008d40:	04076713          	ori	a4,a4,64
80008d44:	46b2                	lw	a3,12(sp)
80008d46:	078a                	slli	a5,a5,0x2
80008d48:	97b6                	add	a5,a5,a3
80008d4a:	c398                	sw	a4,0(a5)
#endif

    return status_success;
80008d4c:	4781                	li	a5,0

80008d4e <.L71>:
}
80008d4e:	853e                	mv	a0,a5
80008d50:	0141                	addi	sp,sp,16
80008d52:	8082                	ret

Disassembly of section .text.pcfg_dcdc_set_voltage:

80008d54 <pcfg_dcdc_set_voltage>:
{
80008d54:	1101                	addi	sp,sp,-32
80008d56:	c62a                	sw	a0,12(sp)
80008d58:	87ae                	mv	a5,a1
80008d5a:	00f11523          	sh	a5,10(sp)
    hpm_stat_t stat = status_success;
80008d5e:	ce02                	sw	zero,28(sp)
    if ((mv < PCFG_SOC_DCDC_MIN_VOLTAGE_IN_MV) || (mv > PCFG_SOC_DCDC_MAX_VOLTAGE_IN_MV)) {
80008d60:	00a15703          	lhu	a4,10(sp)
80008d64:	25700793          	li	a5,599
80008d68:	00e7f863          	bgeu	a5,a4,80008d78 <.L26>
80008d6c:	00a15703          	lhu	a4,10(sp)
80008d70:	55f00793          	li	a5,1375
80008d74:	00e7f463          	bgeu	a5,a4,80008d7c <.L27>

80008d78 <.L26>:
        return status_invalid_argument;
80008d78:	4789                	li	a5,2
80008d7a:	a831                	j	80008d96 <.L28>

80008d7c <.L27>:
    ptr->DCDC_MODE = (ptr->DCDC_MODE & ~PCFG_DCDC_MODE_VOLT_MASK) | PCFG_DCDC_MODE_VOLT_SET(mv);
80008d7c:	47b2                	lw	a5,12(sp)
80008d7e:	4b98                	lw	a4,16(a5)
80008d80:	77fd                	lui	a5,0xfffff
80008d82:	8f7d                	and	a4,a4,a5
80008d84:	00a15683          	lhu	a3,10(sp)
80008d88:	6785                	lui	a5,0x1
80008d8a:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80008d8c:	8ff5                	and	a5,a5,a3
80008d8e:	8f5d                	or	a4,a4,a5
80008d90:	47b2                	lw	a5,12(sp)
80008d92:	cb98                	sw	a4,16(a5)
    return stat;
80008d94:	47f2                	lw	a5,28(sp)

80008d96 <.L28>:
}
80008d96:	853e                	mv	a0,a5
80008d98:	6105                	addi	sp,sp,32
80008d9a:	8082                	ret

Disassembly of section .text.qeiv2_config_z_phase_counter_mode:

80008d9c <qeiv2_config_z_phase_counter_mode>:
{
80008d9c:	1141                	addi	sp,sp,-16
80008d9e:	c62a                	sw	a0,12(sp)
80008da0:	87ae                	mv	a5,a1
80008da2:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_ZCNTCFG_MASK) | QEIV2_CR_ZCNTCFG_SET(mode);
80008da6:	47b2                	lw	a5,12(sp)
80008da8:	4398                	lw	a4,0(a5)
80008daa:	ffc007b7          	lui	a5,0xffc00
80008dae:	17fd                	addi	a5,a5,-1 # ffbfffff <__AHB_SRAM_segment_end__+0xf9f7fff>
80008db0:	8f7d                	and	a4,a4,a5
80008db2:	00b14783          	lbu	a5,11(sp)
80008db6:	01679693          	slli	a3,a5,0x16
80008dba:	004007b7          	lui	a5,0x400
80008dbe:	8ff5                	and	a5,a5,a3
80008dc0:	8f5d                	or	a4,a4,a5
80008dc2:	47b2                	lw	a5,12(sp)
80008dc4:	c398                	sw	a4,0(a5)
}
80008dc6:	0001                	nop
80008dc8:	0141                	addi	sp,sp,16
80008dca:	8082                	ret

Disassembly of section .text.qeiv2_config_z_phase_calibration:

80008dcc <qeiv2_config_z_phase_calibration>:
{
80008dcc:	1101                	addi	sp,sp,-32
80008dce:	c62a                	sw	a0,12(sp)
80008dd0:	c42e                	sw	a1,8(sp)
80008dd2:	87b2                	mv	a5,a2
80008dd4:	8736                	mv	a4,a3
80008dd6:	00f103a3          	sb	a5,7(sp)
80008dda:	87ba                	mv	a5,a4
80008ddc:	00f10323          	sb	a5,6(sp)
    uint32_t tmp = qeiv2_x->CR;
80008de0:	47b2                	lw	a5,12(sp)
80008de2:	439c                	lw	a5,0(a5)
80008de4:	ce3e                	sw	a5,28(sp)
    qeiv2_x->PHIDX = QEIV2_PHIDX_PHIDX_SET(phidx);
80008de6:	47b2                	lw	a5,12(sp)
80008de8:	4722                	lw	a4,8(sp)
80008dea:	c7d8                	sw	a4,12(a5)
    if (enable) {
80008dec:	00714783          	lbu	a5,7(sp)
80008df0:	c799                	beqz	a5,80008dfe <.L8>
        tmp |= QEIV2_CR_PHCALIZ_MASK;
80008df2:	4772                	lw	a4,28(sp)
80008df4:	002007b7          	lui	a5,0x200
80008df8:	8fd9                	or	a5,a5,a4
80008dfa:	ce3e                	sw	a5,28(sp)
80008dfc:	a039                	j	80008e0a <.L9>

80008dfe <.L8>:
        tmp &= ~QEIV2_CR_PHCALIZ_MASK;
80008dfe:	4772                	lw	a4,28(sp)
80008e00:	ffe007b7          	lui	a5,0xffe00
80008e04:	17fd                	addi	a5,a5,-1 # ffdfffff <__AHB_SRAM_segment_end__+0xfbf7fff>
80008e06:	8ff9                	and	a5,a5,a4
80008e08:	ce3e                	sw	a5,28(sp)

80008e0a <.L9>:
    if (ignore_ab) {
80008e0a:	00614783          	lbu	a5,6(sp)
80008e0e:	c799                	beqz	a5,80008e1c <.L10>
        tmp |= QEIV2_CR_Z_ONLY_EN_MASK;
80008e10:	4772                	lw	a4,28(sp)
80008e12:	001007b7          	lui	a5,0x100
80008e16:	8fd9                	or	a5,a5,a4
80008e18:	ce3e                	sw	a5,28(sp)
80008e1a:	a039                	j	80008e28 <.L11>

80008e1c <.L10>:
        tmp &= ~QEIV2_CR_Z_ONLY_EN_MASK;
80008e1c:	4772                	lw	a4,28(sp)
80008e1e:	fff007b7          	lui	a5,0xfff00
80008e22:	17fd                	addi	a5,a5,-1 # ffefffff <__AHB_SRAM_segment_end__+0xfcf7fff>
80008e24:	8ff9                	and	a5,a5,a4
80008e26:	ce3e                	sw	a5,28(sp)

80008e28 <.L11>:
    qeiv2_x->CR = tmp;
80008e28:	47b2                	lw	a5,12(sp)
80008e2a:	4772                	lw	a4,28(sp)
80008e2c:	c398                	sw	a4,0(a5)
}
80008e2e:	0001                	nop
80008e30:	6105                	addi	sp,sp,32
80008e32:	8082                	ret

Disassembly of section .text.qeiv2_set_work_mode:

80008e34 <qeiv2_set_work_mode>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] mode @ref qeiv2_work_mode_t
 */
static inline void qeiv2_set_work_mode(QEIV2_Type *qeiv2_x, qeiv2_work_mode_t mode)
{
80008e34:	1141                	addi	sp,sp,-16
80008e36:	c62a                	sw	a0,12(sp)
80008e38:	87ae                	mv	a5,a1
80008e3a:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_ENCTYP_MASK) | QEIV2_CR_ENCTYP_SET(mode);
80008e3e:	47b2                	lw	a5,12(sp)
80008e40:	439c                	lw	a5,0(a5)
80008e42:	ff87f713          	andi	a4,a5,-8
80008e46:	00b14783          	lbu	a5,11(sp)
80008e4a:	8b9d                	andi	a5,a5,7
80008e4c:	8f5d                	or	a4,a4,a5
80008e4e:	47b2                	lw	a5,12(sp)
80008e50:	c398                	sw	a4,0(a5)
}
80008e52:	0001                	nop
80008e54:	0141                	addi	sp,sp,16
80008e56:	8082                	ret

Disassembly of section .text.qeiv2_config_abz_uvw_signal_edge:

80008e58 <qeiv2_config_abz_uvw_signal_edge>:
 * @param[in] sigz_en enable signal Z/W
 * @param[in] posedge_en enable rise edge
 * @param[in] negedge_en enable fall edge
 */
static inline void qeiv2_config_abz_uvw_signal_edge(QEIV2_Type *qeiv2_x, bool siga_en, bool sigb_en, bool sigz_en, bool posedge_en, bool negedge_en)
{
80008e58:	1141                	addi	sp,sp,-16
80008e5a:	c62a                	sw	a0,12(sp)
80008e5c:	852e                	mv	a0,a1
80008e5e:	85b2                	mv	a1,a2
80008e60:	8636                	mv	a2,a3
80008e62:	86ba                	mv	a3,a4
80008e64:	873e                	mv	a4,a5
80008e66:	87aa                	mv	a5,a0
80008e68:	00f105a3          	sb	a5,11(sp)
80008e6c:	87ae                	mv	a5,a1
80008e6e:	00f10523          	sb	a5,10(sp)
80008e72:	87b2                	mv	a5,a2
80008e74:	00f104a3          	sb	a5,9(sp)
80008e78:	87b6                	mv	a5,a3
80008e7a:	00f10423          	sb	a5,8(sp)
80008e7e:	87ba                	mv	a5,a4
80008e80:	00f103a3          	sb	a5,7(sp)
    qeiv2_x->QEI_CFG = (qeiv2_x->QEI_CFG & ~(QEIV2_QEI_CFG_SIGA_EN_MASK | QEIV2_QEI_CFG_SIGB_EN_MASK | QEIV2_QEI_CFG_SIGZ_EN_MASK
80008e84:	47b2                	lw	a5,12(sp)
80008e86:	1007a783          	lw	a5,256(a5)
80008e8a:	fe07f713          	andi	a4,a5,-32
                                           | QEIV2_QEI_CFG_POSIDGE_EN_MASK | QEIV2_QEI_CFG_NEGEDGE_EN_MASK))
                     | (QEIV2_QEI_CFG_SIGA_EN_SET(siga_en) | QEIV2_QEI_CFG_SIGB_EN_SET(sigb_en) | QEIV2_QEI_CFG_SIGZ_EN_SET(sigz_en)
80008e8e:	00b14683          	lbu	a3,11(sp)
80008e92:	00a14783          	lbu	a5,10(sp)
80008e96:	0786                	slli	a5,a5,0x1
80008e98:	8b89                	andi	a5,a5,2
80008e9a:	8edd                	or	a3,a3,a5
80008e9c:	00914783          	lbu	a5,9(sp)
80008ea0:	078a                	slli	a5,a5,0x2
80008ea2:	8b91                	andi	a5,a5,4
80008ea4:	8edd                	or	a3,a3,a5
                     | QEIV2_QEI_CFG_POSIDGE_EN_SET(posedge_en) | QEIV2_QEI_CFG_NEGEDGE_EN_SET(negedge_en));
80008ea6:	00814783          	lbu	a5,8(sp)
80008eaa:	078e                	slli	a5,a5,0x3
80008eac:	8ba1                	andi	a5,a5,8
80008eae:	8edd                	or	a3,a3,a5
80008eb0:	00714783          	lbu	a5,7(sp)
80008eb4:	0792                	slli	a5,a5,0x4
80008eb6:	8bc1                	andi	a5,a5,16
80008eb8:	8fd5                	or	a5,a5,a3
                     | (QEIV2_QEI_CFG_SIGA_EN_SET(siga_en) | QEIV2_QEI_CFG_SIGB_EN_SET(sigb_en) | QEIV2_QEI_CFG_SIGZ_EN_SET(sigz_en)
80008eba:	8f5d                	or	a4,a4,a5
    qeiv2_x->QEI_CFG = (qeiv2_x->QEI_CFG & ~(QEIV2_QEI_CFG_SIGA_EN_MASK | QEIV2_QEI_CFG_SIGB_EN_MASK | QEIV2_QEI_CFG_SIGZ_EN_MASK
80008ebc:	47b2                	lw	a5,12(sp)
80008ebe:	10e7a023          	sw	a4,256(a5)
}
80008ec2:	0001                	nop
80008ec4:	0141                	addi	sp,sp,16
80008ec6:	8082                	ret

Disassembly of section .text.console_init:

80008ec8 <console_init>:
#include "hpm_uart_drv.h"

static UART_Type* g_console_uart = NULL;

hpm_stat_t console_init(console_config_t *cfg)
{
80008ec8:	7139                	addi	sp,sp,-64
80008eca:	de06                	sw	ra,60(sp)
80008ecc:	c62a                	sw	a0,12(sp)
    hpm_stat_t stat = status_fail;
80008ece:	4785                	li	a5,1
80008ed0:	d63e                	sw	a5,44(sp)

    /* disable buffer in standard library */
    setvbuf(stdin, NULL, _IONBF, 0);
80008ed2:	012007b7          	lui	a5,0x1200
80008ed6:	04c7a783          	lw	a5,76(a5) # 120004c <stdin>
80008eda:	4681                	li	a3,0
80008edc:	4609                	li	a2,2
80008ede:	4581                	li	a1,0
80008ee0:	853e                	mv	a0,a5
80008ee2:	2c41                	jal	80009172 <setvbuf>
    setvbuf(stdout, NULL, _IONBF, 0);
80008ee4:	012007b7          	lui	a5,0x1200
80008ee8:	0487a783          	lw	a5,72(a5) # 1200048 <stdout>
80008eec:	4681                	li	a3,0
80008eee:	4609                	li	a2,2
80008ef0:	4581                	li	a1,0
80008ef2:	853e                	mv	a0,a5
80008ef4:	2cbd                	jal	80009172 <setvbuf>

    if (cfg->type == CONSOLE_TYPE_UART) {
80008ef6:	47b2                	lw	a5,12(sp)
80008ef8:	439c                	lw	a5,0(a5)
80008efa:	eba1                	bnez	a5,80008f4a <.L2>

80008efc <.LBB2>:
        uart_config_t config = {0};
80008efc:	c802                	sw	zero,16(sp)
80008efe:	ca02                	sw	zero,20(sp)
80008f00:	cc02                	sw	zero,24(sp)
80008f02:	ce02                	sw	zero,28(sp)
80008f04:	d002                	sw	zero,32(sp)
80008f06:	d202                	sw	zero,36(sp)
80008f08:	d402                	sw	zero,40(sp)
        uart_default_config((UART_Type *)cfg->base, &config);
80008f0a:	47b2                	lw	a5,12(sp)
80008f0c:	43dc                	lw	a5,4(a5)
80008f0e:	873e                	mv	a4,a5
80008f10:	081c                	addi	a5,sp,16
80008f12:	85be                	mv	a1,a5
80008f14:	853a                	mv	a0,a4
80008f16:	d53fe0ef          	jal	80007c68 <uart_default_config>
        config.src_freq_in_hz = cfg->src_freq_in_hz;
80008f1a:	47b2                	lw	a5,12(sp)
80008f1c:	479c                	lw	a5,8(a5)
80008f1e:	c83e                	sw	a5,16(sp)
        config.baudrate = cfg->baudrate;
80008f20:	47b2                	lw	a5,12(sp)
80008f22:	47dc                	lw	a5,12(a5)
80008f24:	ca3e                	sw	a5,20(sp)
        stat = uart_init((UART_Type *)cfg->base, &config);
80008f26:	47b2                	lw	a5,12(sp)
80008f28:	43dc                	lw	a5,4(a5)
80008f2a:	873e                	mv	a4,a5
80008f2c:	081c                	addi	a5,sp,16
80008f2e:	85be                	mv	a1,a5
80008f30:	853a                	mv	a0,a4
80008f32:	bf3fb0ef          	jal	80004b24 <uart_init>
80008f36:	d62a                	sw	a0,44(sp)
        if (status_success == stat) {
80008f38:	57b2                	lw	a5,44(sp)
80008f3a:	eb81                	bnez	a5,80008f4a <.L2>
            g_console_uart = (UART_Type *)cfg->base;
80008f3c:	47b2                	lw	a5,12(sp)
80008f3e:	43dc                	lw	a5,4(a5)
80008f40:	873e                	mv	a4,a5
80008f42:	012007b7          	lui	a5,0x1200
80008f46:	02e7a223          	sw	a4,36(a5) # 1200024 <g_console_uart>

80008f4a <.L2>:
        }
    }

    return stat;
80008f4a:	57b2                	lw	a5,44(sp)
}
80008f4c:	853e                	mv	a0,a5
80008f4e:	50f2                	lw	ra,60(sp)
80008f50:	6121                	addi	sp,sp,64
80008f52:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_write:

80008f54 <__SEGGER_RTL_X_file_write>:
__attribute__((used)) FILE *stdin  = &__SEGGER_RTL_stdin_file;  /* NOTE: Provide implementation of stdin for RTL. */
__attribute__((used)) FILE *stdout = &__SEGGER_RTL_stdout_file; /* NOTE: Provide implementation of stdout for RTL. */
__attribute__((used)) FILE *stderr = &__SEGGER_RTL_stderr_file; /* NOTE: Provide implementation of stderr for RTL. */

__attribute__((used)) int __SEGGER_RTL_X_file_write(__SEGGER_RTL_FILE *file, const char *data, unsigned int size)
{
80008f54:	7179                	addi	sp,sp,-48
80008f56:	d606                	sw	ra,44(sp)
80008f58:	c62a                	sw	a0,12(sp)
80008f5a:	c42e                	sw	a1,8(sp)
80008f5c:	c232                	sw	a2,4(sp)
    unsigned int count;
    (void)file;
    for (count = 0; count < size; count++) {
80008f5e:	ce02                	sw	zero,28(sp)
80008f60:	a0b9                	j	80008fae <.L13>

80008f62 <.L17>:
        if (data[count] == '\n') {
80008f62:	4722                	lw	a4,8(sp)
80008f64:	47f2                	lw	a5,28(sp)
80008f66:	97ba                	add	a5,a5,a4
80008f68:	0007c703          	lbu	a4,0(a5)
80008f6c:	47a9                	li	a5,10
80008f6e:	00f71d63          	bne	a4,a5,80008f88 <.L20>
            while (status_success != uart_send_byte(g_console_uart, '\r')) {
80008f72:	0001                	nop

80008f74 <.L15>:
80008f74:	012007b7          	lui	a5,0x1200
80008f78:	0247a783          	lw	a5,36(a5) # 1200024 <g_console_uart>
80008f7c:	45b5                	li	a1,13
80008f7e:	853e                	mv	a0,a5
80008f80:	d71fb0ef          	jal	80004cf0 <uart_send_byte>
80008f84:	87aa                	mv	a5,a0
80008f86:	f7fd                	bnez	a5,80008f74 <.L15>

80008f88 <.L20>:
            }
        }
        while (status_success != uart_send_byte(g_console_uart, data[count])) {
80008f88:	0001                	nop

80008f8a <.L16>:
80008f8a:	012007b7          	lui	a5,0x1200
80008f8e:	0247a683          	lw	a3,36(a5) # 1200024 <g_console_uart>
80008f92:	4722                	lw	a4,8(sp)
80008f94:	47f2                	lw	a5,28(sp)
80008f96:	97ba                	add	a5,a5,a4
80008f98:	0007c783          	lbu	a5,0(a5)
80008f9c:	85be                	mv	a1,a5
80008f9e:	8536                	mv	a0,a3
80008fa0:	d51fb0ef          	jal	80004cf0 <uart_send_byte>
80008fa4:	87aa                	mv	a5,a0
80008fa6:	f3f5                	bnez	a5,80008f8a <.L16>
    for (count = 0; count < size; count++) {
80008fa8:	47f2                	lw	a5,28(sp)
80008faa:	0785                	addi	a5,a5,1
80008fac:	ce3e                	sw	a5,28(sp)

80008fae <.L13>:
80008fae:	4772                	lw	a4,28(sp)
80008fb0:	4792                	lw	a5,4(sp)
80008fb2:	faf768e3          	bltu	a4,a5,80008f62 <.L17>
        }
    }
    while (status_success != uart_flush(g_console_uart)) {
80008fb6:	0001                	nop

80008fb8 <.L18>:
80008fb8:	012007b7          	lui	a5,0x1200
80008fbc:	0247a783          	lw	a5,36(a5) # 1200024 <g_console_uart>
80008fc0:	853e                	mv	a0,a5
80008fc2:	f9ffe0ef          	jal	80007f60 <uart_flush>
80008fc6:	87aa                	mv	a5,a0
80008fc8:	fbe5                	bnez	a5,80008fb8 <.L18>
    }
    return count;
80008fca:	47f2                	lw	a5,28(sp)

}
80008fcc:	853e                	mv	a0,a5
80008fce:	50b2                	lw	ra,44(sp)
80008fd0:	6145                	addi	sp,sp,48
80008fd2:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_stat:

80008fd4 <__SEGGER_RTL_X_file_stat>:
    }
    return 1;
}

__attribute__((used)) int __SEGGER_RTL_X_file_stat(__SEGGER_RTL_FILE *stream)
{
80008fd4:	1141                	addi	sp,sp,-16
80008fd6:	c62a                	sw	a0,12(sp)
    (void) stream;
    return 0;
80008fd8:	4781                	li	a5,0
}
80008fda:	853e                	mv	a0,a5
80008fdc:	0141                	addi	sp,sp,16
80008fde:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_bufsize:

80008fe0 <__SEGGER_RTL_X_file_bufsize>:

__attribute__((used)) int __SEGGER_RTL_X_file_bufsize(__SEGGER_RTL_FILE *stream)
{
80008fe0:	1141                	addi	sp,sp,-16
80008fe2:	c62a                	sw	a0,12(sp)
    (void) stream;
    return 1;
80008fe4:	4785                	li	a5,1
}
80008fe6:	853e                	mv	a0,a5
80008fe8:	0141                	addi	sp,sp,16
80008fea:	8082                	ret

Disassembly of section .text.qeiv2_get_current_count:

80008fec <qeiv2_get_current_count>:
{
80008fec:	1141                	addi	sp,sp,-16
80008fee:	c62a                	sw	a0,12(sp)
80008ff0:	87ae                	mv	a5,a1
80008ff2:	00f105a3          	sb	a5,11(sp)
    return *(&qeiv2_x->COUNT[QEIV2_COUNT_CURRENT].Z + type);
80008ff6:	47b2                	lw	a5,12(sp)
80008ff8:	03078713          	addi	a4,a5,48
80008ffc:	00b14783          	lbu	a5,11(sp)
80009000:	078a                	slli	a5,a5,0x2
80009002:	97ba                	add	a5,a5,a4
80009004:	439c                	lw	a5,0(a5)
}
80009006:	853e                	mv	a0,a5
80009008:	0141                	addi	sp,sp,16
8000900a:	8082                	ret

Disassembly of section .text.qeiv2_get_current_phase_phcnt:

8000900c <qeiv2_get_current_phase_phcnt>:
{
8000900c:	1101                	addi	sp,sp,-32
8000900e:	ce06                	sw	ra,28(sp)
80009010:	c62a                	sw	a0,12(sp)
    return QEIV2_COUNT_PH_PHCNT_GET(qeiv2_get_current_count(qeiv2_x, qeiv2_counter_type_phase));
80009012:	4585                	li	a1,1
80009014:	4532                	lw	a0,12(sp)
80009016:	3fd9                	jal	80008fec <qeiv2_get_current_count>
80009018:	872a                	mv	a4,a0
8000901a:	002007b7          	lui	a5,0x200
8000901e:	17fd                	addi	a5,a5,-1 # 1fffff <__AXI_SRAM_segment_size__+0x17ffff>
80009020:	8ff9                	and	a5,a5,a4
}
80009022:	853e                	mv	a0,a5
80009024:	40f2                	lw	ra,28(sp)
80009026:	6105                	addi	sp,sp,32
80009028:	8082                	ret

Disassembly of section .text.libc.__riscv_save_12:

8000902a <__riscv_save_12>:
8000902a:	7139                	addi	sp,sp,-64
8000902c:	4301                	li	t1,0
8000902e:	c66e                	sw	s11,12(sp)
80009030:	a019                	j	80009036 <.L__riscv_save_s10_down>

80009032 <__riscv_save_10>:
80009032:	7139                	addi	sp,sp,-64
80009034:	4341                	li	t1,16

80009036 <.L__riscv_save_s10_down>:
80009036:	c86a                	sw	s10,16(sp)
80009038:	ca66                	sw	s9,20(sp)
8000903a:	cc62                	sw	s8,24(sp)
8000903c:	ce5e                	sw	s7,28(sp)
8000903e:	a021                	j	80009046 <.L__riscv_save_s6_down>

80009040 <__riscv_save_4>:
80009040:	7139                	addi	sp,sp,-64
80009042:	02000313          	li	t1,32

80009046 <.L__riscv_save_s6_down>:
80009046:	d05a                	sw	s6,32(sp)
80009048:	d256                	sw	s5,36(sp)
8000904a:	d452                	sw	s4,40(sp)
8000904c:	d64e                	sw	s3,44(sp)
8000904e:	d84a                	sw	s2,48(sp)
80009050:	da26                	sw	s1,52(sp)
80009052:	dc22                	sw	s0,56(sp)
80009054:	de06                	sw	ra,60(sp)
80009056:	911a                	add	sp,sp,t1
80009058:	8282                	jr	t0

Disassembly of section .text.libc.__riscv_restore_12:

8000905a <__riscv_restore_12>:
8000905a:	4db2                	lw	s11,12(sp)
8000905c:	0141                	addi	sp,sp,16

8000905e <__riscv_restore_11>:
8000905e:	4d02                	lw	s10,0(sp)

80009060 <__riscv_restore_10>:
80009060:	4c92                	lw	s9,4(sp)

80009062 <__riscv_restore_9>:
80009062:	4c22                	lw	s8,8(sp)

80009064 <__riscv_restore_8>:
80009064:	4bb2                	lw	s7,12(sp)
80009066:	0141                	addi	sp,sp,16

80009068 <__riscv_restore_7>:
80009068:	4b02                	lw	s6,0(sp)

8000906a <__riscv_restore_6>:
8000906a:	4a92                	lw	s5,4(sp)

8000906c <__riscv_restore_5>:
8000906c:	4a22                	lw	s4,8(sp)

8000906e <__riscv_restore_4>:
8000906e:	49b2                	lw	s3,12(sp)
80009070:	0141                	addi	sp,sp,16

80009072 <__riscv_restore_3>:
80009072:	4902                	lw	s2,0(sp)

80009074 <__riscv_restore_2>:
80009074:	4492                	lw	s1,4(sp)

80009076 <__riscv_restore_1>:
80009076:	4422                	lw	s0,8(sp)

80009078 <__riscv_restore_0>:
80009078:	40b2                	lw	ra,12(sp)
8000907a:	0141                	addi	sp,sp,16
8000907c:	8082                	ret

Disassembly of section .text.libc.itoa:

8000907e <itoa>:
8000907e:	1141                	addi	sp,sp,-16
80009080:	c606                	sw	ra,12(sp)
80009082:	c422                	sw	s0,8(sp)
80009084:	842e                	mv	s0,a1
80009086:	00055963          	bgez	a0,80009098 <itoa+0x1a>
8000908a:	45a9                	li	a1,10
8000908c:	00b61663          	bne	a2,a1,80009098 <itoa+0x1a>
80009090:	4629                	li	a2,10
80009092:	4685                	li	a3,1
80009094:	85a2                	mv	a1,s0
80009096:	a019                	j	8000909c <itoa+0x1e>
80009098:	85a2                	mv	a1,s0
8000909a:	4681                	li	a3,0
8000909c:	dfcfc0ef          	jal	80005698 <__SEGGER_RTL_xtoa>
800090a0:	8522                	mv	a0,s0
800090a2:	40b2                	lw	ra,12(sp)
800090a4:	4422                	lw	s0,8(sp)
800090a6:	0141                	addi	sp,sp,16
800090a8:	8082                	ret

Disassembly of section .text.libc.abort:

800090aa <abort>:
800090aa:	1141                	addi	sp,sp,-16
800090ac:	c606                	sw	ra,12(sp)
800090ae:	4501                	li	a0,0
800090b0:	2011                	jal	800090b4 <raise>
800090b2:	bff5                	j	800090ae <abort+0x4>

Disassembly of section .text.libc.raise:

800090b4 <raise>:
800090b4:	1141                	addi	sp,sp,-16
800090b6:	c606                	sw	ra,12(sp)
800090b8:	4615                	li	a2,5
800090ba:	55fd                	li	a1,-1
800090bc:	04a66163          	bltu	a2,a0,800090fe <raise+0x4a>
800090c0:	00251693          	slli	a3,a0,0x2
800090c4:	01200637          	lui	a2,0x1200
800090c8:	00060613          	mv	a2,a2
800090cc:	96b2                	add	a3,a3,a2
800090ce:	4290                	lw	a2,0(a3)
800090d0:	80005737          	lui	a4,0x80005
800090d4:	75470713          	addi	a4,a4,1876 # 80005754 <__SEGGER_RTL_SIGNAL_SIG_IGN>
800090d8:	c298                	sw	a4,0(a3)
800090da:	c615                	beqz	a2,80009106 <raise+0x52>
800090dc:	800057b7          	lui	a5,0x80005
800090e0:	75278793          	addi	a5,a5,1874 # 80005752 <__SEGGER_RTL_SIGNAL_SIG_ERR>
800090e4:	00f60d63          	beq	a2,a5,800090fe <raise+0x4a>
800090e8:	00e60a63          	beq	a2,a4,800090fc <raise+0x48>
800090ec:	800055b7          	lui	a1,0x80005
800090f0:	75058593          	addi	a1,a1,1872 # 80005750 <__SEGGER_RTL_SIGNAL_SIG_DFL>
800090f4:	00b60963          	beq	a2,a1,80009106 <raise+0x52>
800090f8:	c28c                	sw	a1,0(a3)
800090fa:	9602                	jalr	a2
800090fc:	4581                	li	a1,0
800090fe:	852e                	mv	a0,a1
80009100:	40b2                	lw	ra,12(sp)
80009102:	0141                	addi	sp,sp,16
80009104:	8082                	ret
80009106:	4505                	li	a0,1
80009108:	f5df90ef          	jal	80003064 <exit>

Disassembly of section .text.libc.__SEGGER_RTL_puts_no_nl:

8000910c <__SEGGER_RTL_puts_no_nl>:
8000910c:	1141                	addi	sp,sp,-16
8000910e:	c606                	sw	ra,12(sp)
80009110:	c422                	sw	s0,8(sp)
80009112:	c226                	sw	s1,4(sp)
80009114:	012005b7          	lui	a1,0x1200
80009118:	0485a403          	lw	s0,72(a1) # 1200048 <stdout>
8000911c:	84aa                	mv	s1,a0
8000911e:	35f000ef          	jal	80009c7c <strlen>
80009122:	862a                	mv	a2,a0
80009124:	8522                	mv	a0,s0
80009126:	85a6                	mv	a1,s1
80009128:	40b2                	lw	ra,12(sp)
8000912a:	4422                	lw	s0,8(sp)
8000912c:	4492                	lw	s1,4(sp)
8000912e:	0141                	addi	sp,sp,16
80009130:	b515                	j	80008f54 <__SEGGER_RTL_X_file_write>

Disassembly of section .text.libc.fwrite:

80009132 <fwrite>:
80009132:	1101                	addi	sp,sp,-32
80009134:	ce06                	sw	ra,28(sp)
80009136:	cc22                	sw	s0,24(sp)
80009138:	ca26                	sw	s1,20(sp)
8000913a:	c84a                	sw	s2,16(sp)
8000913c:	c64e                	sw	s3,12(sp)
8000913e:	84b6                	mv	s1,a3
80009140:	89b2                	mv	s3,a2
80009142:	842e                	mv	s0,a1
80009144:	892a                	mv	s2,a0
80009146:	8536                	mv	a0,a3
80009148:	3571                	jal	80008fd4 <__SEGGER_RTL_X_file_stat>
8000914a:	00054663          	bltz	a0,80009156 <fwrite+0x24>
8000914e:	02898633          	mul	a2,s3,s0
80009152:	00867463          	bgeu	a2,s0,8000915a <fwrite+0x28>
80009156:	4501                	li	a0,0
80009158:	a031                	j	80009164 <fwrite+0x32>
8000915a:	8526                	mv	a0,s1
8000915c:	85ca                	mv	a1,s2
8000915e:	3bdd                	jal	80008f54 <__SEGGER_RTL_X_file_write>
80009160:	02855533          	divu	a0,a0,s0
80009164:	40f2                	lw	ra,28(sp)
80009166:	4462                	lw	s0,24(sp)
80009168:	44d2                	lw	s1,20(sp)
8000916a:	4942                	lw	s2,16(sp)
8000916c:	49b2                	lw	s3,12(sp)
8000916e:	6105                	addi	sp,sp,32
80009170:	8082                	ret

Disassembly of section .text.libc.setvbuf:

80009172 <setvbuf>:
80009172:	4501                	li	a0,0
80009174:	8082                	ret

Disassembly of section .text.libc.__fixunssfdi:

80009176 <__fixunssfdi>:
80009176:	e0050553          	fmv.x.w	a0,fa0
8000917a:	04054a63          	bltz	a0,800091ce <.L__fixunssfdi_zero_result>
8000917e:	00151613          	slli	a2,a0,0x1
80009182:	8261                	srli	a2,a2,0x18
80009184:	f8160613          	addi	a2,a2,-127 # 11fff81 <_flash_size+0x1fff81>
80009188:	04064363          	bltz	a2,800091ce <.L__fixunssfdi_zero_result>
8000918c:	800006b7          	lui	a3,0x80000
80009190:	02000293          	li	t0,32
80009194:	00565b63          	bge	a2,t0,800091aa <.L__fixunssfdi_long_shift>
80009198:	40c00633          	neg	a2,a2
8000919c:	067d                	addi	a2,a2,31
8000919e:	0522                	slli	a0,a0,0x8
800091a0:	8d55                	or	a0,a0,a3
800091a2:	00c55533          	srl	a0,a0,a2
800091a6:	4581                	li	a1,0
800091a8:	8082                	ret

800091aa <.L__fixunssfdi_long_shift>:
800091aa:	40c00633          	neg	a2,a2
800091ae:	03f60613          	addi	a2,a2,63
800091b2:	02064163          	bltz	a2,800091d4 <.L__fixunssfdi_overflow_result>
800091b6:	00851593          	slli	a1,a0,0x8
800091ba:	8dd5                	or	a1,a1,a3
800091bc:	4501                	li	a0,0
800091be:	c619                	beqz	a2,800091cc <.L__fixunssfdi_shift_32>
800091c0:	40c006b3          	neg	a3,a2
800091c4:	00d59533          	sll	a0,a1,a3
800091c8:	00c5d5b3          	srl	a1,a1,a2

800091cc <.L__fixunssfdi_shift_32>:
800091cc:	8082                	ret

800091ce <.L__fixunssfdi_zero_result>:
800091ce:	4501                	li	a0,0
800091d0:	4581                	li	a1,0
800091d2:	8082                	ret

800091d4 <.L__fixunssfdi_overflow_result>:
800091d4:	557d                	li	a0,-1
800091d6:	55fd                	li	a1,-1
800091d8:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ldouble_to_double:

800091da <__SEGGER_RTL_ldouble_to_double>:
800091da:	00169793          	slli	a5,a3,0x1
800091de:	453d                	li	a0,15
800091e0:	83c5                	srli	a5,a5,0x11
800091e2:	052a                	slli	a0,a0,0xa
800091e4:	80000837          	lui	a6,0x80000
800091e8:	00f56663          	bltu	a0,a5,800091f4 <__SEGGER_RTL_ldouble_to_double+0x1a>
800091ec:	4501                	li	a0,0
800091ee:	0106f5b3          	and	a1,a3,a6
800091f2:	8082                	ret
800091f4:	5545                	li	a0,-15
800091f6:	6711                	lui	a4,0x4
800091f8:	052a                	slli	a0,a0,0xa
800091fa:	953e                	add	a0,a0,a5
800091fc:	3ff70713          	addi	a4,a4,1023 # 43ff <__HEAPSIZE__+0x3ff>
80009200:	83a9                	srli	a5,a5,0xa
80009202:	00e50963          	beq	a0,a4,80009214 <__SEGGER_RTL_ldouble_to_double+0x3a>
80009206:	0117b713          	sltiu	a4,a5,17
8000920a:	40e00733          	neg	a4,a4
8000920e:	8ef9                	and	a3,a3,a4
80009210:	8e79                	and	a2,a2,a4
80009212:	8df9                	and	a1,a1,a4
80009214:	4741                	li	a4,16
80009216:	00f77463          	bgeu	a4,a5,8000921e <__SEGGER_RTL_ldouble_to_double+0x44>
8000921a:	7ff00513          	li	a0,2047
8000921e:	0106f733          	and	a4,a3,a6
80009222:	0552                	slli	a0,a0,0x14
80009224:	8d59                	or	a0,a0,a4
80009226:	01c65713          	srli	a4,a2,0x1c
8000922a:	0692                	slli	a3,a3,0x4
8000922c:	0612                	slli	a2,a2,0x4
8000922e:	01c5d793          	srli	a5,a1,0x1c
80009232:	8ed9                	or	a3,a3,a4
80009234:	06b2                	slli	a3,a3,0xc
80009236:	00c6d593          	srli	a1,a3,0xc
8000923a:	8dc9                	or	a1,a1,a0
8000923c:	00f66533          	or	a0,a2,a5
80009240:	8082                	ret

Disassembly of section .text.libc.__trunctfsf2:

80009242 <__trunctfsf2>:
80009242:	1141                	addi	sp,sp,-16
80009244:	c606                	sw	ra,12(sp)
80009246:	4118                	lw	a4,0(a0)
80009248:	414c                	lw	a1,4(a0)
8000924a:	4510                	lw	a2,8(a0)
8000924c:	4554                	lw	a3,12(a0)
8000924e:	853a                	mv	a0,a4
80009250:	3769                	jal	800091da <__SEGGER_RTL_ldouble_to_double>
80009252:	e04fc0ef          	jal	80005856 <__truncdfsf2>
80009256:	40b2                	lw	ra,12(sp)
80009258:	0141                	addi	sp,sp,16
8000925a:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_signbit:

8000925c <__SEGGER_RTL_float32_signbit>:
8000925c:	e0050553          	fmv.x.w	a0,fa0
80009260:	817d                	srli	a0,a0,0x1f
80009262:	8082                	ret

Disassembly of section .text.libc.ldexpf:

80009264 <ldexpf>:
80009264:	e00505d3          	fmv.x.w	a1,fa0
80009268:	00159613          	slli	a2,a1,0x1
8000926c:	8261                	srli	a2,a2,0x18
8000926e:	f0160693          	addi	a3,a2,-255
80009272:	f0200713          	li	a4,-254
80009276:	02e6ec63          	bltu	a3,a4,800092ae <ldexpf+0x4a>
8000927a:	9532                	add	a0,a0,a2
8000927c:	fff50613          	addi	a2,a0,-1 # f03fffff <__AHB_SRAM_segment_end__+0x1f7fff>
80009280:	0fd00693          	li	a3,253
80009284:	00c6e963          	bltu	a3,a2,80009296 <ldexpf+0x32>
80009288:	80800637          	lui	a2,0x80800
8000928c:	167d                	addi	a2,a2,-1 # 807fffff <__FLASH_segment_used_end__+0x7f5a07>
8000928e:	8df1                	and	a1,a1,a2
80009290:	055e                	slli	a0,a0,0x17
80009292:	8d4d                	or	a0,a0,a1
80009294:	a819                	j	800092aa <ldexpf+0x46>
80009296:	00152513          	slti	a0,a0,1
8000929a:	80000637          	lui	a2,0x80000
8000929e:	8df1                	and	a1,a1,a2
800092a0:	157d                	addi	a0,a0,-1
800092a2:	7f800637          	lui	a2,0x7f800
800092a6:	8d71                	and	a0,a0,a2
800092a8:	8d4d                	or	a0,a0,a1
800092aa:	f0050553          	fmv.w.x	fa0,a0
800092ae:	8082                	ret

Disassembly of section .text.libc.floorf:

800092b0 <floorf>:
800092b0:	e0050553          	fmv.x.w	a0,fa0
800092b4:	e00515d3          	fclass.s	a1,fa0
800092b8:	00151613          	slli	a2,a0,0x1
800092bc:	3bd5f693          	andi	a3,a1,957
800092c0:	01865593          	srli	a1,a2,0x18
800092c4:	eea9                	bnez	a3,8000931e <floorf+0x6e>
800092c6:	07e00613          	li	a2,126
800092ca:	00b66763          	bltu	a2,a1,800092d8 <floorf+0x28>
800092ce:	04055563          	bgez	a0,80009318 <floorf+0x68>
800092d2:	bf800537          	lui	a0,0xbf800
800092d6:	a835                	j	80009312 <floorf+0x62>
800092d8:	09500613          	li	a2,149
800092dc:	02b66d63          	bltu	a2,a1,80009316 <floorf+0x66>
800092e0:	f8158593          	addi	a1,a1,-127
800092e4:	ff800637          	lui	a2,0xff800
800092e8:	00052693          	slti	a3,a0,0
800092ec:	40b65633          	sra	a2,a2,a1
800092f0:	8e69                	and	a2,a2,a0
800092f2:	00b51533          	sll	a0,a0,a1
800092f6:	0016c693          	xori	a3,a3,1
800092fa:	0526                	slli	a0,a0,0x9
800092fc:	8125                	srli	a0,a0,0x9
800092fe:	00153513          	seqz	a0,a0
80009302:	8d55                	or	a0,a0,a3
80009304:	008006b7          	lui	a3,0x800
80009308:	00b6d5b3          	srl	a1,a3,a1
8000930c:	157d                	addi	a0,a0,-1 # bf7fffff <__FLASH_segment_end__+0x3e7fffff>
8000930e:	8d6d                	and	a0,a0,a1
80009310:	9532                	add	a0,a0,a2
80009312:	f0050553          	fmv.w.x	fa0,a0
80009316:	8082                	ret
80009318:	f0000553          	fmv.w.x	fa0,zero
8000931c:	8082                	ret
8000931e:	f9f5                	bnez	a1,80009312 <floorf+0x62>
80009320:	800005b7          	lui	a1,0x80000
80009324:	8d6d                	and	a0,a0,a1
80009326:	b7f5                	j	80009312 <floorf+0x62>

Disassembly of section .text.libc.__udivdi3:

80009328 <__udivdi3>:
80009328:	872e                	mv	a4,a1
8000932a:	e2b1                	bnez	a3,8000936e <__udivdi3+0x46>
8000932c:	2a070863          	beqz	a4,800095dc <__udivdi3+0x2b4>
80009330:	01865793          	srli	a5,a2,0x18
80009334:	8fd5                	or	a5,a5,a3
80009336:	ef85                	bnez	a5,8000936e <__udivdi3+0x46>
80009338:	00563813          	sltiu	a6,a2,5
8000933c:	0016b793          	seqz	a5,a3
80009340:	0107f7b3          	and	a5,a5,a6
80009344:	3c078363          	beqz	a5,8000970a <__udivdi3+0x3e2>
80009348:	4689                	li	a3,2
8000934a:	3ec6ce63          	blt	a3,a2,80009746 <__udivdi3+0x41e>
8000934e:	4785                	li	a5,1
80009350:	86aa                	mv	a3,a0
80009352:	28f60f63          	beq	a2,a5,800095f0 <__udivdi3+0x2c8>
80009356:	4681                	li	a3,0
80009358:	4789                	li	a5,2
8000935a:	4701                	li	a4,0
8000935c:	28f61a63          	bne	a2,a5,800095f0 <__udivdi3+0x2c8>
80009360:	8105                	srli	a0,a0,0x1
80009362:	01f59693          	slli	a3,a1,0x1f
80009366:	8ec9                	or	a3,a3,a0
80009368:	0015d713          	srli	a4,a1,0x1
8000936c:	a451                	j	800095f0 <__udivdi3+0x2c8>
8000936e:	14068e63          	beqz	a3,800094ca <__udivdi3+0x1a2>
80009372:	0106d813          	srli	a6,a3,0x10
80009376:	00155293          	srli	t0,a0,0x1
8000937a:	01f59713          	slli	a4,a1,0x1f
8000937e:	0015d893          	srli	a7,a1,0x1
80009382:	00165313          	srli	t1,a2,0x1
80009386:	8000a3b7          	lui	t2,0x8000a
8000938a:	81438393          	addi	t2,t2,-2028 # 80009814 <__SEGGER_RTL_Moeller_inverse_lut>
8000938e:	00183793          	seqz	a5,a6
80009392:	00e2e2b3          	or	t0,t0,a4
80009396:	00479813          	slli	a6,a5,0x4
8000939a:	010697b3          	sll	a5,a3,a6
8000939e:	0187d713          	srli	a4,a5,0x18
800093a2:	00173713          	seqz	a4,a4
800093a6:	070e                	slli	a4,a4,0x3
800093a8:	00e79e33          	sll	t3,a5,a4
800093ac:	00e86833          	or	a6,a6,a4
800093b0:	01ce5793          	srli	a5,t3,0x1c
800093b4:	0017b793          	seqz	a5,a5
800093b8:	078a                	slli	a5,a5,0x2
800093ba:	00fe1e33          	sll	t3,t3,a5
800093be:	00f86833          	or	a6,a6,a5
800093c2:	01ee5713          	srli	a4,t3,0x1e
800093c6:	00173713          	seqz	a4,a4
800093ca:	0706                	slli	a4,a4,0x1
800093cc:	00ee17b3          	sll	a5,t3,a4
800093d0:	00e86733          	or	a4,a6,a4
800093d4:	fff7c793          	not	a5,a5
800093d8:	83fd                	srli	a5,a5,0x1f
800093da:	8f5d                	or	a4,a4,a5
800093dc:	00e697b3          	sll	a5,a3,a4
800093e0:	01f74813          	xori	a6,a4,31
800093e4:	01035733          	srl	a4,t1,a6
800093e8:	00e7efb3          	or	t6,a5,a4
800093ec:	001ff313          	andi	t1,t6,1
800093f0:	016fd713          	srli	a4,t6,0x16
800093f4:	0706                	slli	a4,a4,0x1
800093f6:	971e                	add	a4,a4,t2
800093f8:	c0075383          	lhu	t2,-1024(a4)
800093fc:	00bfd713          	srli	a4,t6,0xb
80009400:	001fde13          	srli	t3,t6,0x1
80009404:	00170e93          	addi	t4,a4,1
80009408:	02738733          	mul	a4,t2,t2
8000940c:	03d73eb3          	mulhu	t4,a4,t4
80009410:	8f7e                	mv	t5,t6
80009412:	9e1a                	add	t3,t3,t1
80009414:	40600333          	neg	t1,t1
80009418:	0392                	slli	t2,t2,0x4
8000941a:	fffec713          	not	a4,t4
8000941e:	93ba                	add	t2,t2,a4
80009420:	0013d713          	srli	a4,t2,0x1
80009424:	00e37333          	and	t1,t1,a4
80009428:	87fe                	mv	a5,t6
8000942a:	03c38733          	mul	a4,t2,t3
8000942e:	40e30733          	sub	a4,t1,a4
80009432:	00f39313          	slli	t1,t2,0xf
80009436:	02e3b733          	mulhu	a4,t2,a4
8000943a:	8305                	srli	a4,a4,0x1
8000943c:	00e30e33          	add	t3,t1,a4
80009440:	03fe0333          	mul	t1,t3,t6
80009444:	03fe33b3          	mulhu	t2,t3,t6
80009448:	9f1a                	add	t5,t5,t1
8000944a:	006f3733          	sltu	a4,t5,t1
8000944e:	97ba                	add	a5,a5,a4
80009450:	979e                	add	a5,a5,t2
80009452:	40fe0733          	sub	a4,t3,a5
80009456:	03173333          	mulhu	t1,a4,a7
8000945a:	03170733          	mul	a4,a4,a7
8000945e:	00e283b3          	add	t2,t0,a4
80009462:	0053b7b3          	sltu	a5,t2,t0
80009466:	989a                	add	a7,a7,t1
80009468:	00f88333          	add	t1,a7,a5
8000946c:	00130893          	addi	a7,t1,1
80009470:	03f887b3          	mul	a5,a7,t6
80009474:	40f287b3          	sub	a5,t0,a5
80009478:	00f3b733          	sltu	a4,t2,a5
8000947c:	40e00733          	neg	a4,a4
80009480:	01f772b3          	and	t0,a4,t6
80009484:	92be                	add	t0,t0,a5
80009486:	00f3e363          	bltu	t2,a5,8000948c <__udivdi3+0x164>
8000948a:	8346                	mv	t1,a7
8000948c:	01f2b733          	sltu	a4,t0,t6
80009490:	00174713          	xori	a4,a4,1
80009494:	971a                	add	a4,a4,t1
80009496:	01075733          	srl	a4,a4,a6
8000949a:	fff70793          	addi	a5,a4,-1
8000949e:	00f73733          	sltu	a4,a4,a5
800094a2:	177d                	addi	a4,a4,-1
800094a4:	8ff9                	and	a5,a5,a4
800094a6:	02f68833          	mul	a6,a3,a5
800094aa:	02f638b3          	mulhu	a7,a2,a5
800094ae:	02f60733          	mul	a4,a2,a5
800094b2:	9846                	add	a6,a6,a7
800094b4:	41058833          	sub	a6,a1,a6
800094b8:	00e535b3          	sltu	a1,a0,a4
800094bc:	40b805b3          	sub	a1,a6,a1
800094c0:	12d58163          	beq	a1,a3,800095e2 <__udivdi3+0x2ba>
800094c4:	00d5b533          	sltu	a0,a1,a3
800094c8:	a205                	j	800095e8 <__udivdi3+0x2c0>
800094ca:	10070963          	beqz	a4,800095dc <__udivdi3+0x2b4>
800094ce:	12c77463          	bgeu	a4,a2,800095f6 <__udivdi3+0x2ce>
800094d2:	01065693          	srli	a3,a2,0x10
800094d6:	00155893          	srli	a7,a0,0x1
800094da:	8000a837          	lui	a6,0x8000a
800094de:	81480813          	addi	a6,a6,-2028 # 80009814 <__SEGGER_RTL_Moeller_inverse_lut>
800094e2:	0016b693          	seqz	a3,a3
800094e6:	0692                	slli	a3,a3,0x4
800094e8:	00d61733          	sll	a4,a2,a3
800094ec:	01875793          	srli	a5,a4,0x18
800094f0:	0017b793          	seqz	a5,a5
800094f4:	078e                	slli	a5,a5,0x3
800094f6:	00f71733          	sll	a4,a4,a5
800094fa:	8edd                	or	a3,a3,a5
800094fc:	01c75793          	srli	a5,a4,0x1c
80009500:	0017b793          	seqz	a5,a5
80009504:	078a                	slli	a5,a5,0x2
80009506:	00f71733          	sll	a4,a4,a5
8000950a:	8edd                	or	a3,a3,a5
8000950c:	01e75793          	srli	a5,a4,0x1e
80009510:	0017b793          	seqz	a5,a5
80009514:	0786                	slli	a5,a5,0x1
80009516:	00f71733          	sll	a4,a4,a5
8000951a:	8edd                	or	a3,a3,a5
8000951c:	fff74713          	not	a4,a4
80009520:	837d                	srli	a4,a4,0x1f
80009522:	8ed9                	or	a3,a3,a4
80009524:	00d59733          	sll	a4,a1,a3
80009528:	01f6c793          	xori	a5,a3,31
8000952c:	00d512b3          	sll	t0,a0,a3
80009530:	00d616b3          	sll	a3,a2,a3
80009534:	00f8d633          	srl	a2,a7,a5
80009538:	0016f593          	andi	a1,a3,1
8000953c:	00b6d793          	srli	a5,a3,0xb
80009540:	0166d513          	srli	a0,a3,0x16
80009544:	0506                	slli	a0,a0,0x1
80009546:	9542                	add	a0,a0,a6
80009548:	c0055503          	lhu	a0,-1024(a0)
8000954c:	0016d813          	srli	a6,a3,0x1
80009550:	00c768b3          	or	a7,a4,a2
80009554:	0785                	addi	a5,a5,1
80009556:	02a50733          	mul	a4,a0,a0
8000955a:	02f73733          	mulhu	a4,a4,a5
8000955e:	87b6                	mv	a5,a3
80009560:	982e                	add	a6,a6,a1
80009562:	40b005b3          	neg	a1,a1
80009566:	0512                	slli	a0,a0,0x4
80009568:	fff74713          	not	a4,a4
8000956c:	953a                	add	a0,a0,a4
8000956e:	00155713          	srli	a4,a0,0x1
80009572:	8df9                	and	a1,a1,a4
80009574:	8736                	mv	a4,a3
80009576:	03050633          	mul	a2,a0,a6
8000957a:	8d91                	sub	a1,a1,a2
8000957c:	00f51613          	slli	a2,a0,0xf
80009580:	02b53533          	mulhu	a0,a0,a1
80009584:	8105                	srli	a0,a0,0x1
80009586:	9532                	add	a0,a0,a2
80009588:	02d505b3          	mul	a1,a0,a3
8000958c:	02d53633          	mulhu	a2,a0,a3
80009590:	97ae                	add	a5,a5,a1
80009592:	00b7b5b3          	sltu	a1,a5,a1
80009596:	972e                	add	a4,a4,a1
80009598:	9732                	add	a4,a4,a2
8000959a:	8d19                	sub	a0,a0,a4
8000959c:	031535b3          	mulhu	a1,a0,a7
800095a0:	03150533          	mul	a0,a0,a7
800095a4:	00a28733          	add	a4,t0,a0
800095a8:	00573533          	sltu	a0,a4,t0
800095ac:	95c6                	add	a1,a1,a7
800095ae:	952e                	add	a0,a0,a1
800095b0:	00150613          	addi	a2,a0,1
800095b4:	02d605b3          	mul	a1,a2,a3
800095b8:	40b287b3          	sub	a5,t0,a1
800095bc:	00f735b3          	sltu	a1,a4,a5
800095c0:	40b005b3          	neg	a1,a1
800095c4:	8df5                	and	a1,a1,a3
800095c6:	95be                	add	a1,a1,a5
800095c8:	00f76363          	bltu	a4,a5,800095ce <__udivdi3+0x2a6>
800095cc:	8532                	mv	a0,a2
800095ce:	4701                	li	a4,0
800095d0:	00d5b5b3          	sltu	a1,a1,a3
800095d4:	0015c693          	xori	a3,a1,1
800095d8:	96aa                	add	a3,a3,a0
800095da:	a819                	j	800095f0 <__udivdi3+0x2c8>
800095dc:	02c556b3          	divu	a3,a0,a2
800095e0:	a801                	j	800095f0 <__udivdi3+0x2c8>
800095e2:	8d19                	sub	a0,a0,a4
800095e4:	00c53533          	sltu	a0,a0,a2
800095e8:	4701                	li	a4,0
800095ea:	00154693          	xori	a3,a0,1
800095ee:	96be                	add	a3,a3,a5
800095f0:	8536                	mv	a0,a3
800095f2:	85ba                	mv	a1,a4
800095f4:	8082                	ret
800095f6:	02c758b3          	divu	a7,a4,a2
800095fa:	01065693          	srli	a3,a2,0x10
800095fe:	00155293          	srli	t0,a0,0x1
80009602:	8000a837          	lui	a6,0x8000a
80009606:	81480813          	addi	a6,a6,-2028 # 80009814 <__SEGGER_RTL_Moeller_inverse_lut>
8000960a:	0016b693          	seqz	a3,a3
8000960e:	02c885b3          	mul	a1,a7,a2
80009612:	0692                	slli	a3,a3,0x4
80009614:	8f0d                	sub	a4,a4,a1
80009616:	00d617b3          	sll	a5,a2,a3
8000961a:	0187d593          	srli	a1,a5,0x18
8000961e:	0015b593          	seqz	a1,a1
80009622:	058e                	slli	a1,a1,0x3
80009624:	00b797b3          	sll	a5,a5,a1
80009628:	8dd5                	or	a1,a1,a3
8000962a:	01c7d693          	srli	a3,a5,0x1c
8000962e:	0016b693          	seqz	a3,a3
80009632:	068a                	slli	a3,a3,0x2
80009634:	00d797b3          	sll	a5,a5,a3
80009638:	8dd5                	or	a1,a1,a3
8000963a:	01e7d693          	srli	a3,a5,0x1e
8000963e:	0016b693          	seqz	a3,a3
80009642:	0686                	slli	a3,a3,0x1
80009644:	00d797b3          	sll	a5,a5,a3
80009648:	8dd5                	or	a1,a1,a3
8000964a:	fff7c693          	not	a3,a5
8000964e:	82fd                	srli	a3,a3,0x1f
80009650:	8dd5                	or	a1,a1,a3
80009652:	00b71733          	sll	a4,a4,a1
80009656:	01f5c793          	xori	a5,a1,31
8000965a:	00b51333          	sll	t1,a0,a1
8000965e:	00b61633          	sll	a2,a2,a1
80009662:	00f2d5b3          	srl	a1,t0,a5
80009666:	00167693          	andi	a3,a2,1
8000966a:	00b65793          	srli	a5,a2,0xb
8000966e:	01665513          	srli	a0,a2,0x16
80009672:	0506                	slli	a0,a0,0x1
80009674:	9542                	add	a0,a0,a6
80009676:	c0055503          	lhu	a0,-1024(a0)
8000967a:	00165813          	srli	a6,a2,0x1
8000967e:	00b762b3          	or	t0,a4,a1
80009682:	0785                	addi	a5,a5,1
80009684:	02a50733          	mul	a4,a0,a0
80009688:	02f73733          	mulhu	a4,a4,a5
8000968c:	87b2                	mv	a5,a2
8000968e:	9836                	add	a6,a6,a3
80009690:	40d006b3          	neg	a3,a3
80009694:	0512                	slli	a0,a0,0x4
80009696:	fff74713          	not	a4,a4
8000969a:	953a                	add	a0,a0,a4
8000969c:	00155713          	srli	a4,a0,0x1
800096a0:	8ef9                	and	a3,a3,a4
800096a2:	8732                	mv	a4,a2
800096a4:	030505b3          	mul	a1,a0,a6
800096a8:	8e8d                	sub	a3,a3,a1
800096aa:	00f51593          	slli	a1,a0,0xf
800096ae:	02d53533          	mulhu	a0,a0,a3
800096b2:	8105                	srli	a0,a0,0x1
800096b4:	952e                	add	a0,a0,a1
800096b6:	02c505b3          	mul	a1,a0,a2
800096ba:	02c536b3          	mulhu	a3,a0,a2
800096be:	97ae                	add	a5,a5,a1
800096c0:	00b7b5b3          	sltu	a1,a5,a1
800096c4:	972e                	add	a4,a4,a1
800096c6:	9736                	add	a4,a4,a3
800096c8:	8d19                	sub	a0,a0,a4
800096ca:	025535b3          	mulhu	a1,a0,t0
800096ce:	02550533          	mul	a0,a0,t0
800096d2:	00a307b3          	add	a5,t1,a0
800096d6:	0067b533          	sltu	a0,a5,t1
800096da:	9596                	add	a1,a1,t0
800096dc:	952e                	add	a0,a0,a1
800096de:	00150713          	addi	a4,a0,1
800096e2:	02c705b3          	mul	a1,a4,a2
800096e6:	40b305b3          	sub	a1,t1,a1
800096ea:	00b7b6b3          	sltu	a3,a5,a1
800096ee:	40d006b3          	neg	a3,a3
800096f2:	8ef1                	and	a3,a3,a2
800096f4:	96ae                	add	a3,a3,a1
800096f6:	00b7e363          	bltu	a5,a1,800096fc <__udivdi3+0x3d4>
800096fa:	853a                	mv	a0,a4
800096fc:	00c6b5b3          	sltu	a1,a3,a2
80009700:	0015c693          	xori	a3,a1,1
80009704:	96aa                	add	a3,a3,a0
80009706:	8746                	mv	a4,a7
80009708:	b5e5                	j	800095f0 <__udivdi3+0x2c8>
8000970a:	01065793          	srli	a5,a2,0x10
8000970e:	02c5d733          	divu	a4,a1,a2
80009712:	8edd                	or	a3,a3,a5
80009714:	02c707b3          	mul	a5,a4,a2
80009718:	8d9d                	sub	a1,a1,a5
8000971a:	e6a9                	bnez	a3,80009764 <__udivdi3+0x43c>
8000971c:	01055693          	srli	a3,a0,0x10
80009720:	05c2                	slli	a1,a1,0x10
80009722:	0542                	slli	a0,a0,0x10
80009724:	8dd5                	or	a1,a1,a3
80009726:	8141                	srli	a0,a0,0x10
80009728:	02c5d5b3          	divu	a1,a1,a2
8000972c:	02c587b3          	mul	a5,a1,a2
80009730:	8e9d                	sub	a3,a3,a5
80009732:	06c2                	slli	a3,a3,0x10
80009734:	8d55                	or	a0,a0,a3
80009736:	02c556b3          	divu	a3,a0,a2
8000973a:	05c2                	slli	a1,a1,0x10
8000973c:	96ae                	add	a3,a3,a1
8000973e:	00b6b533          	sltu	a0,a3,a1
80009742:	972a                	add	a4,a4,a0
80009744:	b575                	j	800095f0 <__udivdi3+0x2c8>
80009746:	468d                	li	a3,3
80009748:	06d60d63          	beq	a2,a3,800097c2 <__udivdi3+0x49a>
8000974c:	4681                	li	a3,0
8000974e:	4791                	li	a5,4
80009750:	4701                	li	a4,0
80009752:	e8f61fe3          	bne	a2,a5,800095f0 <__udivdi3+0x2c8>
80009756:	8109                	srli	a0,a0,0x2
80009758:	01e59693          	slli	a3,a1,0x1e
8000975c:	8ec9                	or	a3,a3,a0
8000975e:	0025d713          	srli	a4,a1,0x2
80009762:	b579                	j	800095f0 <__udivdi3+0x2c8>
80009764:	01855813          	srli	a6,a0,0x18
80009768:	05a2                	slli	a1,a1,0x8
8000976a:	00851793          	slli	a5,a0,0x8
8000976e:	01051693          	slli	a3,a0,0x10
80009772:	0ff57893          	zext.b	a7,a0
80009776:	0105e5b3          	or	a1,a1,a6
8000977a:	83e1                	srli	a5,a5,0x18
8000977c:	0186d813          	srli	a6,a3,0x18
80009780:	02c5d533          	divu	a0,a1,a2
80009784:	02c506b3          	mul	a3,a0,a2
80009788:	0562                	slli	a0,a0,0x18
8000978a:	8d95                	sub	a1,a1,a3
8000978c:	05a2                	slli	a1,a1,0x8
8000978e:	8ddd                	or	a1,a1,a5
80009790:	02c5d6b3          	divu	a3,a1,a2
80009794:	02c687b3          	mul	a5,a3,a2
80009798:	06c2                	slli	a3,a3,0x10
8000979a:	8d9d                	sub	a1,a1,a5
8000979c:	9536                	add	a0,a0,a3
8000979e:	05a2                	slli	a1,a1,0x8
800097a0:	0105e5b3          	or	a1,a1,a6
800097a4:	02c5d6b3          	divu	a3,a1,a2
800097a8:	02c687b3          	mul	a5,a3,a2
800097ac:	06a2                	slli	a3,a3,0x8
800097ae:	8d9d                	sub	a1,a1,a5
800097b0:	05a2                	slli	a1,a1,0x8
800097b2:	0115e5b3          	or	a1,a1,a7
800097b6:	02c5d5b3          	divu	a1,a1,a2
800097ba:	9536                	add	a0,a0,a3
800097bc:	00b506b3          	add	a3,a0,a1
800097c0:	bd05                	j	800095f0 <__udivdi3+0x2c8>
800097c2:	555555b7          	lui	a1,0x55555
800097c6:	55558593          	addi	a1,a1,1365 # 55555555 <_extram_size+0x53555555>
800097ca:	02a5b633          	mulhu	a2,a1,a0
800097ce:	02a58533          	mul	a0,a1,a0
800097d2:	02e5b6b3          	mulhu	a3,a1,a4
800097d6:	02e585b3          	mul	a1,a1,a4
800097da:	962e                	add	a2,a2,a1
800097dc:	00b635b3          	sltu	a1,a2,a1
800097e0:	9532                	add	a0,a0,a2
800097e2:	95b6                	add	a1,a1,a3
800097e4:	00c536b3          	sltu	a3,a0,a2
800097e8:	96ae                	add	a3,a3,a1
800097ea:	00d60733          	add	a4,a2,a3
800097ee:	9536                	add	a0,a0,a3
800097f0:	00c73633          	sltu	a2,a4,a2
800097f4:	00d536b3          	sltu	a3,a0,a3
800097f8:	0505                	addi	a0,a0,1
800097fa:	95b2                	add	a1,a1,a2
800097fc:	00d70633          	add	a2,a4,a3
80009800:	00153693          	seqz	a3,a0
80009804:	00e63533          	sltu	a0,a2,a4
80009808:	96b2                	add	a3,a3,a2
8000980a:	952e                	add	a0,a0,a1
8000980c:	00c6b733          	sltu	a4,a3,a2
80009810:	972a                	add	a4,a4,a0
80009812:	bbf9                	j	800095f0 <__udivdi3+0x2c8>

Disassembly of section .text.libc.memset:

80009c14 <memset>:
80009c14:	872a                	mv	a4,a0
80009c16:	c22d                	beqz	a2,80009c78 <.Lmemset_memset_end>

80009c18 <.Lmemset_unaligned_byte_set_loop>:
80009c18:	01e51693          	slli	a3,a0,0x1e
80009c1c:	c699                	beqz	a3,80009c2a <.Lmemset_fast_set>
80009c1e:	00b50023          	sb	a1,0(a0)
80009c22:	0505                	addi	a0,a0,1
80009c24:	167d                	addi	a2,a2,-1 # ff7fffff <__AHB_SRAM_segment_end__+0xf5f7fff>
80009c26:	fa6d                	bnez	a2,80009c18 <.Lmemset_unaligned_byte_set_loop>
80009c28:	a881                	j	80009c78 <.Lmemset_memset_end>

80009c2a <.Lmemset_fast_set>:
80009c2a:	0ff5f593          	zext.b	a1,a1
80009c2e:	00859693          	slli	a3,a1,0x8
80009c32:	8dd5                	or	a1,a1,a3
80009c34:	01059693          	slli	a3,a1,0x10
80009c38:	8dd5                	or	a1,a1,a3
80009c3a:	02000693          	li	a3,32
80009c3e:	00d66f63          	bltu	a2,a3,80009c5c <.Lmemset_word_set>

80009c42 <.Lmemset_fast_set_loop>:
80009c42:	c10c                	sw	a1,0(a0)
80009c44:	c14c                	sw	a1,4(a0)
80009c46:	c50c                	sw	a1,8(a0)
80009c48:	c54c                	sw	a1,12(a0)
80009c4a:	c90c                	sw	a1,16(a0)
80009c4c:	c94c                	sw	a1,20(a0)
80009c4e:	cd0c                	sw	a1,24(a0)
80009c50:	cd4c                	sw	a1,28(a0)
80009c52:	9536                	add	a0,a0,a3
80009c54:	8e15                	sub	a2,a2,a3
80009c56:	fed676e3          	bgeu	a2,a3,80009c42 <.Lmemset_fast_set_loop>
80009c5a:	ce19                	beqz	a2,80009c78 <.Lmemset_memset_end>

80009c5c <.Lmemset_word_set>:
80009c5c:	4691                	li	a3,4
80009c5e:	00d66863          	bltu	a2,a3,80009c6e <.Lmemset_byte_set_loop>

80009c62 <.Lmemset_word_set_loop>:
80009c62:	c10c                	sw	a1,0(a0)
80009c64:	9536                	add	a0,a0,a3
80009c66:	8e15                	sub	a2,a2,a3
80009c68:	fed67de3          	bgeu	a2,a3,80009c62 <.Lmemset_word_set_loop>
80009c6c:	c611                	beqz	a2,80009c78 <.Lmemset_memset_end>

80009c6e <.Lmemset_byte_set_loop>:
80009c6e:	00b50023          	sb	a1,0(a0)
80009c72:	0505                	addi	a0,a0,1
80009c74:	167d                	addi	a2,a2,-1
80009c76:	fe65                	bnez	a2,80009c6e <.Lmemset_byte_set_loop>

80009c78 <.Lmemset_memset_end>:
80009c78:	853a                	mv	a0,a4
80009c7a:	8082                	ret

Disassembly of section .text.libc.strlen:

80009c7c <strlen>:
80009c7c:	85aa                	mv	a1,a0
80009c7e:	00357693          	andi	a3,a0,3
80009c82:	c29d                	beqz	a3,80009ca8 <.Lstrlen_aligned>
80009c84:	00054603          	lbu	a2,0(a0)
80009c88:	ce21                	beqz	a2,80009ce0 <.Lstrlen_done>
80009c8a:	0505                	addi	a0,a0,1
80009c8c:	00357693          	andi	a3,a0,3
80009c90:	ce81                	beqz	a3,80009ca8 <.Lstrlen_aligned>
80009c92:	00054603          	lbu	a2,0(a0)
80009c96:	c629                	beqz	a2,80009ce0 <.Lstrlen_done>
80009c98:	0505                	addi	a0,a0,1
80009c9a:	00357693          	andi	a3,a0,3
80009c9e:	c689                	beqz	a3,80009ca8 <.Lstrlen_aligned>
80009ca0:	00054603          	lbu	a2,0(a0)
80009ca4:	ce15                	beqz	a2,80009ce0 <.Lstrlen_done>
80009ca6:	0505                	addi	a0,a0,1

80009ca8 <.Lstrlen_aligned>:
80009ca8:	01010637          	lui	a2,0x1010
80009cac:	10160613          	addi	a2,a2,257 # 1010101 <_flash_size+0x10101>
80009cb0:	00761693          	slli	a3,a2,0x7

80009cb4 <.Lstrlen_wordstrlen>:
80009cb4:	4118                	lw	a4,0(a0)
80009cb6:	0511                	addi	a0,a0,4
80009cb8:	40c707b3          	sub	a5,a4,a2
80009cbc:	fff74713          	not	a4,a4
80009cc0:	8ff9                	and	a5,a5,a4
80009cc2:	8ff5                	and	a5,a5,a3
80009cc4:	dbe5                	beqz	a5,80009cb4 <.Lstrlen_wordstrlen>
80009cc6:	1571                	addi	a0,a0,-4
80009cc8:	01879713          	slli	a4,a5,0x18
80009ccc:	eb11                	bnez	a4,80009ce0 <.Lstrlen_done>
80009cce:	0505                	addi	a0,a0,1
80009cd0:	01079713          	slli	a4,a5,0x10
80009cd4:	e711                	bnez	a4,80009ce0 <.Lstrlen_done>
80009cd6:	0505                	addi	a0,a0,1
80009cd8:	00879713          	slli	a4,a5,0x8
80009cdc:	e311                	bnez	a4,80009ce0 <.Lstrlen_done>
80009cde:	0505                	addi	a0,a0,1

80009ce0 <.Lstrlen_done>:
80009ce0:	8d0d                	sub	a0,a0,a1
80009ce2:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_current_locale:

80009ce4 <__SEGGER_RTL_current_locale>:
80009ce4:	00000537          	lui	a0,0x0
80009ce8:	00450533          	add	a0,a0,tp
80009cec:	00052503          	lw	a0,0(a0) # 0 <__AHB_SRAM_segment_used_size__>
80009cf0:	e519                	bnez	a0,80009cfe <__SEGGER_RTL_current_locale+0x1a>
80009cf2:	00000537          	lui	a0,0x0
80009cf6:	00450533          	add	a0,a0,tp
80009cfa:	00450513          	addi	a0,a0,4 # 4 <__AHB_SRAM_segment_used_size__+0x4>
80009cfe:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_mbtowc:

80009d00 <__SEGGER_RTL_ascii_mbtowc>:
80009d00:	4701                	li	a4,0
80009d02:	c19d                	beqz	a1,80009d28 <__SEGGER_RTL_ascii_mbtowc+0x28>
80009d04:	c215                	beqz	a2,80009d28 <__SEGGER_RTL_ascii_mbtowc+0x28>
80009d06:	0005c603          	lbu	a2,0(a1)
80009d0a:	01861593          	slli	a1,a2,0x18
80009d0e:	0005cc63          	bltz	a1,80009d26 <__SEGGER_RTL_ascii_mbtowc+0x26>
80009d12:	85e1                	srai	a1,a1,0x18
80009d14:	c111                	beqz	a0,80009d18 <__SEGGER_RTL_ascii_mbtowc+0x18>
80009d16:	c110                	sw	a2,0(a0)
80009d18:	0006a023          	sw	zero,0(a3) # 800000 <__DLM_segment_end__+0x5c0000>
80009d1c:	0006a223          	sw	zero,4(a3)
80009d20:	00b03733          	snez	a4,a1
80009d24:	a011                	j	80009d28 <__SEGGER_RTL_ascii_mbtowc+0x28>
80009d26:	5779                	li	a4,-2
80009d28:	853a                	mv	a0,a4
80009d2a:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_wctomb:

80009d2c <__SEGGER_RTL_ascii_wctomb>:
80009d2c:	07f00613          	li	a2,127
80009d30:	00b67463          	bgeu	a2,a1,80009d38 <__SEGGER_RTL_ascii_wctomb+0xc>
80009d34:	5579                	li	a0,-2
80009d36:	8082                	ret
80009d38:	00b50023          	sb	a1,0(a0)
80009d3c:	4505                	li	a0,1
80009d3e:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_isctype:

80009d40 <__SEGGER_RTL_ascii_isctype>:
80009d40:	07f00613          	li	a2,127
80009d44:	02a66263          	bltu	a2,a0,80009d68 <__SEGGER_RTL_ascii_isctype+0x28>
80009d48:	8000a637          	lui	a2,0x8000a
80009d4c:	f0860613          	addi	a2,a2,-248 # 80009f08 <__SEGGER_RTL_ascii_ctype_map>
80009d50:	9532                	add	a0,a0,a2
80009d52:	8000a637          	lui	a2,0x8000a
80009d56:	ebc60613          	addi	a2,a2,-324 # 80009ebc <__SEGGER_RTL_ascii_ctype_mask>
80009d5a:	95b2                	add	a1,a1,a2
80009d5c:	00054503          	lbu	a0,0(a0)
80009d60:	0005c583          	lbu	a1,0(a1)
80009d64:	8d6d                	and	a0,a0,a1
80009d66:	8082                	ret
80009d68:	4501                	li	a0,0
80009d6a:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_iswctype:

80009d6c <__SEGGER_RTL_ascii_iswctype>:
80009d6c:	07f00613          	li	a2,127
80009d70:	02a66263          	bltu	a2,a0,80009d94 <__SEGGER_RTL_ascii_iswctype+0x28>
80009d74:	8000a637          	lui	a2,0x8000a
80009d78:	f0860613          	addi	a2,a2,-248 # 80009f08 <__SEGGER_RTL_ascii_ctype_map>
80009d7c:	9532                	add	a0,a0,a2
80009d7e:	8000a637          	lui	a2,0x8000a
80009d82:	ebc60613          	addi	a2,a2,-324 # 80009ebc <__SEGGER_RTL_ascii_ctype_mask>
80009d86:	95b2                	add	a1,a1,a2
80009d88:	00054503          	lbu	a0,0(a0)
80009d8c:	0005c583          	lbu	a1,0(a1)
80009d90:	8d6d                	and	a0,a0,a1
80009d92:	8082                	ret
80009d94:	4501                	li	a0,0
80009d96:	8082                	ret

Disassembly of section .segger.init.__SEGGER_init_zero:

8000a5c8 <__SEGGER_init_zero>:
8000a5c8:	4008                	lw	a0,0(s0)
8000a5ca:	404c                	lw	a1,4(s0)
8000a5cc:	0421                	addi	s0,s0,8
8000a5ce:	c591                	beqz	a1,8000a5da <.L__SEGGER_init_zero_Done>

8000a5d0 <.L__SEGGER_init_zero_Loop>:
8000a5d0:	00050023          	sb	zero,0(a0)
8000a5d4:	0505                	addi	a0,a0,1
8000a5d6:	15fd                	addi	a1,a1,-1
8000a5d8:	fde5                	bnez	a1,8000a5d0 <.L__SEGGER_init_zero_Loop>

8000a5da <.L__SEGGER_init_zero_Done>:
8000a5da:	8082                	ret

Disassembly of section .segger.init.__SEGGER_init_copy:

8000a5dc <__SEGGER_init_copy>:
8000a5dc:	4008                	lw	a0,0(s0)
8000a5de:	404c                	lw	a1,4(s0)
8000a5e0:	4410                	lw	a2,8(s0)
8000a5e2:	0431                	addi	s0,s0,12
8000a5e4:	ca09                	beqz	a2,8000a5f6 <.L__SEGGER_init_copy_Done>

8000a5e6 <.L__SEGGER_init_copy_Loop>:
8000a5e6:	00058683          	lb	a3,0(a1)
8000a5ea:	00d50023          	sb	a3,0(a0)
8000a5ee:	0505                	addi	a0,a0,1
8000a5f0:	0585                	addi	a1,a1,1
8000a5f2:	167d                	addi	a2,a2,-1
8000a5f4:	fa6d                	bnez	a2,8000a5e6 <.L__SEGGER_init_copy_Loop>

8000a5f6 <.L__SEGGER_init_copy_Done>:
8000a5f6:	8082                	ret
