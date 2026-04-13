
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
8000302a:	05b010ef          	jal	80004884 <l1c_ic_enable>
#endif
#ifdef CONFIG_NOT_ENABLE_DCACHE
        call    l1c_dc_invalidate_all
        call    l1c_dc_disable
#else
        call    l1c_dc_enable
8000302e:	023010ef          	jal	80004850 <l1c_dc_enable>
        call    l1c_dc_invalidate_all
80003032:	5fa040ef          	jal	8000762c <l1c_dc_invalidate_all>

#ifndef __NO_SYSTEM_INIT
        //
        // Call _init
        //
        call    _init
80003036:	144040ef          	jal	8000717a <_init>

8000303a <.Lpcrel_hi0>:
        // Call linker init functions which in turn performs the following:
        // * Perform segment init
        // * Perform heap init (if used)
        // * Call constructors of global Objects (if any exist)
        //
        la      s0, __SEGGER_init_table__       // Set table pointer to start of initialization table
8000303a:	8000a437          	lui	s0,0x8000a
8000303e:	fcc40413          	addi	s0,s0,-52 # 80009fcc <__SEGGER_RTL_ascii_ctype_map+0x80>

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
8000304a:	2aa010ef          	jal	800042f4 <_clean_up>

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
8000305e:	104040ef          	jal	80007162 <reset_handler>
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
8000306a:	0f8040ef          	jal	80007162 <reset_handler>
        tail    exit
8000306e:	bfdd                	j	80003064 <exit>

Disassembly of section .text.core_local_mem_to_sys_address:

800034fe <core_local_mem_to_sys_address>:
#define HPM_CORE0 (0U)
#define HPM_CORE1 (1U)

/* map core local memory(DLM/ILM) to system address */
static inline uint32_t core_local_mem_to_sys_address(uint8_t core_id, uint32_t addr)
{
800034fe:	1141                	addi	sp,sp,-16
80003500:	87aa                	mv	a5,a0
80003502:	c42e                	sw	a1,8(sp)
80003504:	00f107a3          	sb	a5,15(sp)
    (void) core_id;
    return addr;
80003508:	47a2                	lw	a5,8(sp)
}
8000350a:	853e                	mv	a0,a5
8000350c:	0141                	addi	sp,sp,16
8000350e:	8082                	ret

Disassembly of section .text.trgm_output_config:

80003a10 <trgm_output_config>:
 * @param[in] ptr TRGM base address
 * @param[in] output Target output
 * @param[in] config Pointer to output configuration
 */
static inline void trgm_output_config(TRGM_Type *ptr, uint8_t output, trgm_output_t *config)
{
80003a10:	1141                	addi	sp,sp,-16
80003a12:	c62a                	sw	a0,12(sp)
80003a14:	87ae                	mv	a5,a1
80003a16:	c232                	sw	a2,4(sp)
80003a18:	00f105a3          	sb	a5,11(sp)
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003a1c:	4792                	lw	a5,4(sp)
80003a1e:	0087c783          	lbu	a5,8(a5)
80003a22:	86be                	mv	a3,a5
                        | (config->type & TRGM_TRGOCFG_FEDG2PEN_MASK)
80003a24:	4792                	lw	a5,4(sp)
80003a26:	43d8                	lw	a4,4(a5)
80003a28:	000207b7          	lui	a5,0x20
80003a2c:	8ff9                	and	a5,a5,a4
80003a2e:	00f6e733          	or	a4,a3,a5
                        | (config->type & TRGM_TRGOCFG_REDG2PEN_MASK)
80003a32:	4792                	lw	a5,4(sp)
80003a34:	43d4                	lw	a3,4(a5)
80003a36:	67c1                	lui	a5,0x10
80003a38:	8ff5                	and	a5,a5,a3
80003a3a:	00f766b3          	or	a3,a4,a5
                        | TRGM_TRGOCFG_OUTINV_SET(config->invert);
80003a3e:	4792                	lw	a5,4(sp)
80003a40:	0007c783          	lbu	a5,0(a5) # 10000 <__AHB_SRAM_segment_size__+0x8000>
80003a44:	01279713          	slli	a4,a5,0x12
80003a48:	000407b7          	lui	a5,0x40
80003a4c:	8f7d                	and	a4,a4,a5
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003a4e:	00b14783          	lbu	a5,11(sp)
                        | TRGM_TRGOCFG_OUTINV_SET(config->invert);
80003a52:	8f55                	or	a4,a4,a3
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003a54:	46b2                	lw	a3,12(sp)
80003a56:	40078793          	addi	a5,a5,1024 # 40400 <__DLM_segment_size__+0x400>
80003a5a:	078a                	slli	a5,a5,0x2
80003a5c:	97b6                	add	a5,a5,a3
80003a5e:	c398                	sw	a4,0(a5)
}
80003a60:	0001                	nop
80003a62:	0141                	addi	sp,sp,16
80003a64:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_unlock:

80003a66 <pwmv2_shadow_register_unlock>:
 * @brief unlock all shadow register
 *
 * @param[in] pwm_x PWM base address, HPM_PWMx(x=0..n)
 */
static inline void pwmv2_shadow_register_unlock(PWMV2_Type *pwm_x)
{
80003a66:	1141                	addi	sp,sp,-16
80003a68:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL0 = PWM_UNLOCK_KEY;
80003a6a:	47b2                	lw	a5,12(sp)
80003a6c:	b0382737          	lui	a4,0xb0382
80003a70:	60770713          	addi	a4,a4,1543 # b0382607 <__FLASH_segment_end__+0x2f382607>
80003a74:	c398                	sw	a4,0(a5)
}
80003a76:	0001                	nop
80003a78:	0141                	addi	sp,sp,16
80003a7a:	8082                	ret

Disassembly of section .text.pwmv2_set_trigout_cmp_index:

80003a7c <pwmv2_set_trigout_cmp_index>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param trigmux_chn @ref pwm_channel_t
 * @param cmp_index cmp index
 */
static inline void pwmv2_set_trigout_cmp_index(PWMV2_Type *pwm_x, pwm_channel_t trigmux_chn, uint8_t cmp_index)
{
80003a7c:	1141                	addi	sp,sp,-16
80003a7e:	c62a                	sw	a0,12(sp)
80003a80:	87ae                	mv	a5,a1
80003a82:	8732                	mv	a4,a2
80003a84:	00f105a3          	sb	a5,11(sp)
80003a88:	87ba                	mv	a5,a4
80003a8a:	00f10523          	sb	a5,10(sp)
    pwm_x->TRIGGER_CFG[trigmux_chn] = (pwm_x->TRIGGER_CFG[trigmux_chn] & ~PWMV2_TRIGGER_CFG_TRIGGER_OUT_SEL_MASK) | PWMV2_TRIGGER_CFG_TRIGGER_OUT_SEL_SET(cmp_index);
80003a8e:	00b14783          	lbu	a5,11(sp)
80003a92:	4732                	lw	a4,12(sp)
80003a94:	06078793          	addi	a5,a5,96
80003a98:	078a                	slli	a5,a5,0x2
80003a9a:	97ba                	add	a5,a5,a4
80003a9c:	439c                	lw	a5,0(a5)
80003a9e:	fe07f693          	andi	a3,a5,-32
80003aa2:	00a14783          	lbu	a5,10(sp)
80003aa6:	01f7f713          	andi	a4,a5,31
80003aaa:	00b14783          	lbu	a5,11(sp)
80003aae:	8f55                	or	a4,a4,a3
80003ab0:	46b2                	lw	a3,12(sp)
80003ab2:	06078793          	addi	a5,a5,96
80003ab6:	078a                	slli	a5,a5,0x2
80003ab8:	97b6                	add	a5,a5,a3
80003aba:	c398                	sw	a4,0(a5)
}
80003abc:	0001                	nop
80003abe:	0141                	addi	sp,sp,16
80003ac0:	8082                	ret

Disassembly of section .text.pwmv2_disable_software_force:

80003ac2 <pwmv2_disable_software_force>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param chn @ref pwm_channel_t
 */
static inline void pwmv2_disable_software_force(PWMV2_Type *pwm_x, pwm_channel_t chn)
{
80003ac2:	1141                	addi	sp,sp,-16
80003ac4:	c62a                	sw	a0,12(sp)
80003ac6:	87ae                	mv	a5,a1
80003ac8:	00f105a3          	sb	a5,11(sp)
    pwm_x->GLB_CTRL &= ~(PWMV2_GLB_CTRL_SW_FORCE_SET((1 << chn)));
80003acc:	47b2                	lw	a5,12(sp)
80003ace:	1f07a703          	lw	a4,496(a5)
80003ad2:	00b14783          	lbu	a5,11(sp)
80003ad6:	4685                	li	a3,1
80003ad8:	00f697b3          	sll	a5,a3,a5
80003adc:	01079693          	slli	a3,a5,0x10
80003ae0:	00ff07b7          	lui	a5,0xff0
80003ae4:	8ff5                	and	a5,a5,a3
80003ae6:	fff7c793          	not	a5,a5
80003aea:	8f7d                	and	a4,a4,a5
80003aec:	47b2                	lw	a5,12(sp)
80003aee:	1ee7a823          	sw	a4,496(a5) # ff01f0 <__DLM_segment_end__+0xdb01f0>
}
80003af2:	0001                	nop
80003af4:	0141                	addi	sp,sp,16
80003af6:	8082                	ret

Disassembly of section .text.pwmv2_counter_select_data_offset_from_shadow_value:

80003af8 <pwmv2_counter_select_data_offset_from_shadow_value>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 * @param index shadow index
 */
static inline void pwmv2_counter_select_data_offset_from_shadow_value(PWMV2_Type *pwm_x, pwm_counter_t counter, uint8_t index)
{
80003af8:	1141                	addi	sp,sp,-16
80003afa:	c62a                	sw	a0,12(sp)
80003afc:	87ae                	mv	a5,a1
80003afe:	8732                	mv	a4,a2
80003b00:	00f105a3          	sb	a5,11(sp)
80003b04:	87ba                	mv	a5,a4
80003b06:	00f10523          	sb	a5,10(sp)
    pwm_x->CNT[counter].CFG1 = (pwm_x->CNT[counter].CFG1 & ~PWMV2_CNT_CFG1_CNT_IN_OFF_MASK) | PWMV2_CNT_CFG1_CNT_IN_OFF_SET(index);
80003b0a:	00b14783          	lbu	a5,11(sp)
80003b0e:	4732                	lw	a4,12(sp)
80003b10:	05078793          	addi	a5,a5,80
80003b14:	0792                	slli	a5,a5,0x4
80003b16:	97ba                	add	a5,a5,a4
80003b18:	43dc                	lw	a5,4(a5)
80003b1a:	fe07f693          	andi	a3,a5,-32
80003b1e:	00a14783          	lbu	a5,10(sp)
80003b22:	01f7f713          	andi	a4,a5,31
80003b26:	00b14783          	lbu	a5,11(sp)
80003b2a:	8f55                	or	a4,a4,a3
80003b2c:	46b2                	lw	a3,12(sp)
80003b2e:	05078793          	addi	a5,a5,80
80003b32:	0792                	slli	a5,a5,0x4
80003b34:	97b6                	add	a5,a5,a3
80003b36:	c3d8                	sw	a4,4(a5)
}
80003b38:	0001                	nop
80003b3a:	0141                	addi	sp,sp,16
80003b3c:	8082                	ret

Disassembly of section .text.pwmv2_counter_burst_disable:

80003b3e <pwmv2_counter_burst_disable>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 */
static inline void pwmv2_counter_burst_disable(PWMV2_Type *pwm_x, pwm_counter_t counter)
{
80003b3e:	1141                	addi	sp,sp,-16
80003b40:	c62a                	sw	a0,12(sp)
80003b42:	87ae                	mv	a5,a1
80003b44:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT[counter].CFG3 |= PWMV2_CNT_CFG3_CNT_BURST_MASK;
80003b48:	00b14783          	lbu	a5,11(sp)
80003b4c:	4732                	lw	a4,12(sp)
80003b4e:	05078793          	addi	a5,a5,80
80003b52:	0792                	slli	a5,a5,0x4
80003b54:	97ba                	add	a5,a5,a4
80003b56:	47d4                	lw	a3,12(a5)
80003b58:	00b14783          	lbu	a5,11(sp)
80003b5c:	6741                	lui	a4,0x10
80003b5e:	177d                	addi	a4,a4,-1 # ffff <__AHB_SRAM_segment_size__+0x7fff>
80003b60:	8f55                	or	a4,a4,a3
80003b62:	46b2                	lw	a3,12(sp)
80003b64:	05078793          	addi	a5,a5,80
80003b68:	0792                	slli	a5,a5,0x4
80003b6a:	97b6                	add	a5,a5,a3
80003b6c:	c7d8                	sw	a4,12(a5)
}
80003b6e:	0001                	nop
80003b70:	0141                	addi	sp,sp,16
80003b72:	8082                	ret

Disassembly of section .text.pwmv2_disable_counter:

80003b74 <pwmv2_disable_counter>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 */
static inline void pwmv2_disable_counter(PWMV2_Type *pwm_x, pwm_counter_t counter)
{
80003b74:	1141                	addi	sp,sp,-16
80003b76:	c62a                	sw	a0,12(sp)
80003b78:	87ae                	mv	a5,a1
80003b7a:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG &= ~PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET((1 << counter));
80003b7e:	47b2                	lw	a5,12(sp)
80003b80:	5407a703          	lw	a4,1344(a5)
80003b84:	00b14783          	lbu	a5,11(sp)
80003b88:	4685                	li	a3,1
80003b8a:	00f697b3          	sll	a5,a3,a5
80003b8e:	8bbd                	andi	a5,a5,15
80003b90:	fff7c793          	not	a5,a5
80003b94:	8f7d                	and	a4,a4,a5
80003b96:	47b2                	lw	a5,12(sp)
80003b98:	54e7a023          	sw	a4,1344(a5)
}
80003b9c:	0001                	nop
80003b9e:	0141                	addi	sp,sp,16
80003ba0:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_source:

80003ba2 <pwmv2_select_cmp_source>:
 * @param cmp_index cmp index
 * @param cmp_sel @ref pwm_cmp_source_t
 * @param index source index
 */
static inline void pwmv2_select_cmp_source(PWMV2_Type *pwm_x, uint8_t cmp_index, pwm_cmp_source_t cmp_sel, uint8_t index)
{
80003ba2:	1141                	addi	sp,sp,-16
80003ba4:	c62a                	sw	a0,12(sp)
80003ba6:	87ae                	mv	a5,a1
80003ba8:	8736                	mv	a4,a3
80003baa:	00f105a3          	sb	a5,11(sp)
80003bae:	87b2                	mv	a5,a2
80003bb0:	00f10523          	sb	a5,10(sp)
80003bb4:	87ba                	mv	a5,a4
80003bb6:	00f104a3          	sb	a5,9(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_IN_SEL_MASK) | PWMV2_CMP_CFG_CMP_IN_SEL_SET((cmp_sel + index));
80003bba:	00b14783          	lbu	a5,11(sp)
80003bbe:	4732                	lw	a4,12(sp)
80003bc0:	08078793          	addi	a5,a5,128
80003bc4:	0792                	slli	a5,a5,0x4
80003bc6:	97ba                	add	a5,a5,a4
80003bc8:	4398                	lw	a4,0(a5)
80003bca:	ffc107b7          	lui	a5,0xffc10
80003bce:	17fd                	addi	a5,a5,-1 # ffc0ffff <__AHB_SRAM_segment_end__+0xfa07fff>
80003bd0:	00f776b3          	and	a3,a4,a5
80003bd4:	00a14703          	lbu	a4,10(sp)
80003bd8:	00914783          	lbu	a5,9(sp)
80003bdc:	97ba                	add	a5,a5,a4
80003bde:	01079713          	slli	a4,a5,0x10
80003be2:	003f07b7          	lui	a5,0x3f0
80003be6:	8f7d                	and	a4,a4,a5
80003be8:	00b14783          	lbu	a5,11(sp)
80003bec:	8f55                	or	a4,a4,a3
80003bee:	46b2                	lw	a3,12(sp)
80003bf0:	08078793          	addi	a5,a5,128 # 3f0080 <__DLM_segment_end__+0x1b0080>
80003bf4:	0792                	slli	a5,a5,0x4
80003bf6:	97b6                	add	a5,a5,a3
80003bf8:	c398                	sw	a4,0(a5)
}
80003bfa:	0001                	nop
80003bfc:	0141                	addi	sp,sp,16
80003bfe:	8082                	ret

Disassembly of section .text.pwmv2_cmp_select_counter:

80003c00 <pwmv2_cmp_select_counter>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param cmp_index cmp index
 * @param counter_index @ref pwm_counter_t
 */
static inline void pwmv2_cmp_select_counter(PWMV2_Type *pwm_x, uint8_t cmp_index, pwm_counter_t counter_index)
{
80003c00:	1141                	addi	sp,sp,-16
80003c02:	c62a                	sw	a0,12(sp)
80003c04:	87ae                	mv	a5,a1
80003c06:	8732                	mv	a4,a2
80003c08:	00f105a3          	sb	a5,11(sp)
80003c0c:	87ba                	mv	a5,a4
80003c0e:	00f10523          	sb	a5,10(sp)
    if (cmp_index >= 16) {
80003c12:	00b14703          	lbu	a4,11(sp)
80003c16:	47bd                	li	a5,15
80003c18:	02e7fc63          	bgeu	a5,a4,80003c50 <.L21>
        pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_CNT_MASK) | PWMV2_CMP_CFG_CMP_CNT_SET((counter_index));
80003c1c:	00b14783          	lbu	a5,11(sp)
80003c20:	4732                	lw	a4,12(sp)
80003c22:	08078793          	addi	a5,a5,128
80003c26:	0792                	slli	a5,a5,0x4
80003c28:	97ba                	add	a5,a5,a4
80003c2a:	4398                	lw	a4,0(a5)
80003c2c:	77d1                	lui	a5,0xffff4
80003c2e:	17fd                	addi	a5,a5,-1 # ffff3fff <__AHB_SRAM_segment_end__+0xfdebfff>
80003c30:	00f776b3          	and	a3,a4,a5
80003c34:	00a14783          	lbu	a5,10(sp)
80003c38:	07ba                	slli	a5,a5,0xe
80003c3a:	0807c733          	zext.h	a4,a5
80003c3e:	00b14783          	lbu	a5,11(sp)
80003c42:	8f55                	or	a4,a4,a3
80003c44:	46b2                	lw	a3,12(sp)
80003c46:	08078793          	addi	a5,a5,128
80003c4a:	0792                	slli	a5,a5,0x4
80003c4c:	97b6                	add	a5,a5,a3
80003c4e:	c398                	sw	a4,0(a5)

80003c50 <.L21>:
    }
}
80003c50:	0001                	nop
80003c52:	0141                	addi	sp,sp,16
80003c54:	8082                	ret

Disassembly of section .text.adc16_init_pmt_dma:

80003c56 <adc16_init_pmt_dma>:
 *
 * @param[in] ptr An ADC16 peripheral base address.
 * @param[in] addr A start address of DMA write operation.
 */
static inline void adc16_init_pmt_dma(ADC16_Type *ptr, uint32_t addr)
{
80003c56:	1141                	addi	sp,sp,-16
80003c58:	c62a                	sw	a0,12(sp)
80003c5a:	c42e                	sw	a1,8(sp)
    ptr->TRG_DMA_ADDR = addr & ADC16_TRG_DMA_ADDR_TRG_DMA_ADDR_MASK;
80003c5c:	47a2                	lw	a5,8(sp)
80003c5e:	ffc7f713          	andi	a4,a5,-4
80003c62:	47b2                	lw	a5,12(sp)
80003c64:	db98                	sw	a4,48(a5)
}
80003c66:	0001                	nop
80003c68:	0141                	addi	sp,sp,16
80003c6a:	8082                	ret

Disassembly of section .text.init_trigger_mux:

80003c6c <init_trigger_mux>:

/* =======================================================
 * 2. ADC 采样与触发矩阵初始化
 * ======================================================= */
void init_trigger_mux(TRGM_Type * ptr)
{
80003c6c:	7179                	addi	sp,sp,-48
80003c6e:	d606                	sw	ra,44(sp)
80003c70:	c62a                	sw	a0,12(sp)
    trgm_output_t trgm_output_cfg;
    trgm_output_cfg.invert = false;
80003c72:	00010a23          	sb	zero,20(sp)
    trgm_output_cfg.type   = trgm_output_same_as_input;
80003c76:	cc02                	sw	zero,24(sp)
    trgm_output_cfg.input  = BOARD_BLDC_PWM_TRG_ADC;
80003c78:	04800793          	li	a5,72
80003c7c:	00f10e23          	sb	a5,28(sp)
    trgm_output_config(ptr, BOARD_BLDC_TRG_ADC, &trgm_output_cfg);
80003c80:	085c                	addi	a5,sp,20
80003c82:	863e                	mv	a2,a5
80003c84:	03400593          	li	a1,52
80003c88:	4532                	lw	a0,12(sp)
80003c8a:	3359                	jal	80003a10 <trgm_output_config>
}
80003c8c:	0001                	nop
80003c8e:	50b2                	lw	ra,44(sp)
80003c90:	6145                	addi	sp,sp,48
80003c92:	8082                	ret

Disassembly of section .text.init_trigger_cfg:

80003c94 <init_trigger_cfg>:

void init_trigger_cfg(uint8_t trig_ch, bool inten)
{
80003c94:	7139                	addi	sp,sp,-64
80003c96:	de06                	sw	ra,60(sp)
80003c98:	87aa                	mv	a5,a0
80003c9a:	872e                	mv	a4,a1
80003c9c:	00f107a3          	sb	a5,15(sp)
80003ca0:	87ba                	mv	a5,a4
80003ca2:	00f10723          	sb	a5,14(sp)
    adc_pmt_config_t pmt_cfg;
    pmt_cfg.module = BOARD_BLDC_ADC_MODULE;
80003ca6:	4789                	li	a5,2
80003ca8:	00f10e23          	sb	a5,28(sp)
    pmt_cfg.config.adc12.trig_len  = BOARD_BLDC_ADC_PREEMPT_TRIG_LEN;
    pmt_cfg.config.adc12.inten[0] = inten;
    pmt_cfg.config.adc12.adc_ch[0] = BOARD_BLDC_ADC_CH_V;
    pmt_cfg.adc_base.adc12 = BOARD_BLDC_ADC_V_BASE;
#else
    pmt_cfg.config.adc16.trig_ch   = trig_ch;
80003cac:	00f14783          	lbu	a5,15(sp)
80003cb0:	02f10623          	sb	a5,44(sp)
    pmt_cfg.config.adc16.trig_len  = BOARD_BLDC_ADC_PREEMPT_TRIG_LEN;
80003cb4:	4785                	li	a5,1
80003cb6:	02f106a3          	sb	a5,45(sp)
    pmt_cfg.config.adc16.inten[0] = inten;
80003cba:	00e14783          	lbu	a5,14(sp)
80003cbe:	02f10223          	sb	a5,36(sp)
    pmt_cfg.config.adc16.adc_ch[0] = BOARD_BLDC_ADC_CH_V;
80003cc2:	47a9                	li	a5,10
80003cc4:	02f10423          	sb	a5,40(sp)
    pmt_cfg.adc_base.adc16 = BOARD_BLDC_ADC_V_BASE;
80003cc8:	f01047b7          	lui	a5,0xf0104
80003ccc:	d03e                	sw	a5,32(sp)
#endif
    hpm_adc_set_preempt_config(&pmt_cfg);
80003cce:	087c                	addi	a5,sp,28
80003cd0:	853e                	mv	a0,a5
80003cd2:	384030ef          	jal	80007056 <hpm_adc_set_preempt_config>

#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC12
    pmt_cfg.config.adc12.adc_ch[0] = BOARD_BLDC_ADC_CH_U;
    pmt_cfg.adc_base.adc12 = BOARD_BLDC_ADC_U_BASE;
#else
    pmt_cfg.config.adc16.adc_ch[0] = BOARD_BLDC_ADC_CH_U;
80003cd6:	47b9                	li	a5,14
80003cd8:	02f10423          	sb	a5,40(sp)
    pmt_cfg.adc_base.adc16 = BOARD_BLDC_ADC_U_BASE;
80003cdc:	f01007b7          	lui	a5,0xf0100
80003ce0:	d03e                	sw	a5,32(sp)
#endif
    hpm_adc_set_preempt_config(&pmt_cfg);
80003ce2:	087c                	addi	a5,sp,28
80003ce4:	853e                	mv	a0,a5
80003ce6:	370030ef          	jal	80007056 <hpm_adc_set_preempt_config>
}
80003cea:	0001                	nop
80003cec:	50f2                	lw	ra,60(sp)
80003cee:	6121                	addi	sp,sp,64
80003cf0:	8082                	ret

Disassembly of section .text.adc_init:

80003cf2 <adc_init>:

void adc_init(void)
{
80003cf2:	7139                	addi	sp,sp,-64
80003cf4:	de06                	sw	ra,60(sp)
    adc_config_t cfg;
    adc_channel_config_t ch_cfg;
    cfg.module = BOARD_BLDC_ADC_MODULE;
80003cf6:	4789                	li	a5,2
80003cf8:	00f10e23          	sb	a5,28(sp)
    hpm_adc_init_default_config(&cfg);
80003cfc:	087c                	addi	a5,sp,28
80003cfe:	853e                	mv	a0,a5
80003d00:	276030ef          	jal	80006f76 <hpm_adc_init_default_config>
    cfg.adc_base.adc12 = BOARD_BLDC_ADC_U_BASE;
    hpm_adc_init(&cfg);
    cfg.adc_base.adc12 = BOARD_BLDC_ADC_V_BASE;
    hpm_adc_init(&cfg);
#else
    board_init_adc_clock(BOARD_BLDC_ADC_U_BASE, true);
80003d04:	4585                	li	a1,1
80003d06:	f0100537          	lui	a0,0xf0100
80003d0a:	6c1000ef          	jal	80004bca <board_init_adc_clock>
    board_init_adc_clock(BOARD_BLDC_ADC_V_BASE, true);
80003d0e:	4585                	li	a1,1
80003d10:	f0104537          	lui	a0,0xf0104
80003d14:	6b7000ef          	jal	80004bca <board_init_adc_clock>
    cfg.config.adc16.res            = adc16_res_16_bits;
80003d18:	47d5                	li	a5,21
80003d1a:	02f10223          	sb	a5,36(sp)
    cfg.config.adc16.conv_mode      = adc16_conv_mode_preemption;
80003d1e:	478d                	li	a5,3
80003d20:	02f102a3          	sb	a5,37(sp)
    cfg.config.adc16.adc_clk_div    = adc16_clock_divider_4;
80003d24:	4791                	li	a5,4
80003d26:	d43e                	sw	a5,40(sp)
    cfg.config.adc16.sel_sync_ahb   = false;
80003d28:	02010723          	sb	zero,46(sp)
    cfg.config.adc16.adc_ahb_en = true;
80003d2c:	4785                	li	a5,1
80003d2e:	02f107a3          	sb	a5,47(sp)

    cfg.adc_base.adc16 = BOARD_BLDC_ADC_U_BASE;
80003d32:	f01007b7          	lui	a5,0xf0100
80003d36:	d03e                	sw	a5,32(sp)
    hpm_adc_init(&cfg);
80003d38:	087c                	addi	a5,sp,28
80003d3a:	853e                	mv	a0,a5
80003d3c:	29a030ef          	jal	80006fd6 <hpm_adc_init>
    cfg.adc_base.adc16 = BOARD_BLDC_ADC_V_BASE;
80003d40:	f01047b7          	lui	a5,0xf0104
80003d44:	d03e                	sw	a5,32(sp)
    hpm_adc_init(&cfg);
80003d46:	087c                	addi	a5,sp,28
80003d48:	853e                	mv	a0,a5
80003d4a:	28c030ef          	jal	80006fd6 <hpm_adc_init>
#endif

    ch_cfg.module = BOARD_BLDC_ADC_MODULE;
80003d4e:	4789                	li	a5,2
80003d50:	00f10423          	sb	a5,8(sp)
    hpm_adc_init_channel_default_config(&ch_cfg);
80003d54:	003c                	addi	a5,sp,8
80003d56:	853e                	mv	a0,a5
80003d58:	24e030ef          	jal	80006fa6 <hpm_adc_init_channel_default_config>
    hpm_adc_channel_init(&ch_cfg);
    ch_cfg.adc_base.adc12                = BOARD_BLDC_ADC_V_BASE;
    ch_cfg.config.adc12_ch.ch            = BOARD_BLDC_ADC_CH_V;
    hpm_adc_channel_init(&ch_cfg);
#else
    ch_cfg.config.adc16_ch.sample_cycle  = 20;
80003d5c:	47d1                	li	a5,20
80003d5e:	cc3e                	sw	a5,24(sp)
    ch_cfg.adc_base.adc16                = BOARD_BLDC_ADC_U_BASE;
80003d60:	f01007b7          	lui	a5,0xf0100
80003d64:	c63e                	sw	a5,12(sp)
    ch_cfg.config.adc16_ch.ch            = BOARD_BLDC_ADC_CH_U;
80003d66:	47b9                	li	a5,14
80003d68:	00f10823          	sb	a5,16(sp)
    hpm_adc_channel_init(&ch_cfg);
80003d6c:	003c                	addi	a5,sp,8
80003d6e:	853e                	mv	a0,a5
80003d70:	2a6030ef          	jal	80007016 <hpm_adc_channel_init>
    ch_cfg.adc_base.adc16                = BOARD_BLDC_ADC_V_BASE;
80003d74:	f01047b7          	lui	a5,0xf0104
80003d78:	c63e                	sw	a5,12(sp)
    ch_cfg.config.adc16_ch.ch            = BOARD_BLDC_ADC_CH_V;
80003d7a:	47a9                	li	a5,10
80003d7c:	00f10823          	sb	a5,16(sp)
    hpm_adc_channel_init(&ch_cfg);
80003d80:	003c                	addi	a5,sp,8
80003d82:	853e                	mv	a0,a5
80003d84:	292030ef          	jal	80007016 <hpm_adc_channel_init>
#endif

    init_trigger_mux(BOARD_BLDCPWM_TRGM);
80003d88:	f047c537          	lui	a0,0xf047c
80003d8c:	35c5                	jal	80003c6c <init_trigger_mux>
    init_trigger_cfg(BOARD_BLDC_ADC_TRG, false); // 关闭中断，依靠 DMA
80003d8e:	4581                	li	a1,0
80003d90:	4501                	li	a0,0
80003d92:	3709                	jal	80003c94 <init_trigger_cfg>

#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC16
    adc16_enable_pmt_queue(BOARD_BLDC_ADC_U_BASE, BOARD_BLDC_ADC_TRG);
80003d94:	4581                	li	a1,0
80003d96:	f0100537          	lui	a0,0xf0100
80003d9a:	7c5040ef          	jal	80008d5e <adc16_enable_pmt_queue>
    adc16_enable_pmt_queue(BOARD_BLDC_ADC_V_BASE, BOARD_BLDC_ADC_TRG);
80003d9e:	4581                	li	a1,0
80003da0:	f0104537          	lui	a0,0xf0104
80003da4:	7bb040ef          	jal	80008d5e <adc16_enable_pmt_queue>
#endif

    hpm_adc_init_pmt_dma(&hpm_adc_u, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)adc_buff[ADCU_INDEX]));
80003da8:	002007b7          	lui	a5,0x200
80003dac:	00078793          	mv	a5,a5
80003db0:	85be                	mv	a1,a5
80003db2:	4501                	li	a0,0
80003db4:	f4aff0ef          	jal	800034fe <core_local_mem_to_sys_address>
80003db8:	87aa                	mv	a5,a0
80003dba:	85be                	mv	a1,a5
80003dbc:	012007b7          	lui	a5,0x1200
80003dc0:	04078513          	addi	a0,a5,64 # 1200040 <hpm_adc_u>
80003dc4:	2d2030ef          	jal	80007096 <hpm_adc_init_pmt_dma>
    hpm_adc_init_pmt_dma(&hpm_adc_v, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)adc_buff[ADCV_INDEX]));
80003dc8:	002007b7          	lui	a5,0x200
80003dcc:	0c078793          	addi	a5,a5,192 # 2000c0 <adc_buff+0xc0>
80003dd0:	85be                	mv	a1,a5
80003dd2:	4501                	li	a0,0
80003dd4:	f2aff0ef          	jal	800034fe <core_local_mem_to_sys_address>
80003dd8:	87aa                	mv	a5,a0
80003dda:	85be                	mv	a1,a5
80003ddc:	012007b7          	lui	a5,0x1200
80003de0:	03878513          	addi	a0,a5,56 # 1200038 <hpm_adc_v>
80003de4:	2b2030ef          	jal	80007096 <hpm_adc_init_pmt_dma>
}
80003de8:	0001                	nop
80003dea:	50f2                	lw	ra,60(sp)
80003dec:	6121                	addi	sp,sp,64
80003dee:	8082                	ret

Disassembly of section .text.motor_adc_midpoint:

80003df0 <motor_adc_midpoint>:

// 采集 ADC 零点偏移量
void motor_adc_midpoint(void)
{
80003df0:	1101                	addi	sp,sp,-32
80003df2:	ce06                	sw	ra,28(sp)
    uint32_t adc_u_sum = 0;
80003df4:	c602                	sw	zero,12(sp)
    uint32_t adc_v_sum = 0;
80003df6:	c402                	sw	zero,8(sp)
    uint32_t times = 0;
80003df8:	c202                	sw	zero,4(sp)

    printf("Calibrating ADC Midpoint...\n");
80003dfa:	87818513          	addi	a0,gp,-1928 # 80003110 <.LC1>
80003dfe:	1ae020ef          	jal	80005fac <printf>

80003e02 <.L53>:
    do {
        adc_u_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[0][BOARD_BLDC_ADC_TRG*4]);
80003e02:	002007b7          	lui	a5,0x200
80003e06:	00078793          	mv	a5,a5
80003e0a:	439c                	lw	a5,0(a5)
80003e0c:	0047d713          	srli	a4,a5,0x4
80003e10:	6785                	lui	a5,0x1
80003e12:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80003e14:	8ff9                	and	a5,a5,a4
80003e16:	4732                	lw	a4,12(sp)
80003e18:	97ba                	add	a5,a5,a4
80003e1a:	c63e                	sw	a5,12(sp)
        adc_v_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[1][BOARD_BLDC_ADC_TRG*4]);
80003e1c:	002007b7          	lui	a5,0x200
80003e20:	00078793          	mv	a5,a5
80003e24:	0c07a783          	lw	a5,192(a5) # 2000c0 <adc_buff+0xc0>
80003e28:	0047d713          	srli	a4,a5,0x4
80003e2c:	6785                	lui	a5,0x1
80003e2e:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80003e30:	8ff9                	and	a5,a5,a4
80003e32:	4722                	lw	a4,8(sp)
80003e34:	97ba                	add	a5,a5,a4
80003e36:	c43e                	sw	a5,8(sp)
        times++;
80003e38:	4792                	lw	a5,4(sp)
80003e3a:	0785                	addi	a5,a5,1
80003e3c:	c23e                	sw	a5,4(sp)
        board_delay_ms(1);
80003e3e:	4505                	li	a0,1
80003e40:	33b030ef          	jal	8000797a <board_delay_ms>
        if (times >= CURRENT_SET_TIME_MS) {
80003e44:	4712                	lw	a4,4(sp)
80003e46:	0c700793          	li	a5,199
80003e4a:	00e7e363          	bltu	a5,a4,80003e50 <.L55>
        adc_u_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[0][BOARD_BLDC_ADC_TRG*4]);
80003e4e:	bf55                	j	80003e02 <.L53>

80003e50 <.L55>:
            break;
80003e50:	0001                	nop
        }
    } while (1);
    adc_u_midpoint = adc_u_sum / CURRENT_SET_TIME_MS;
80003e52:	4732                	lw	a4,12(sp)
80003e54:	51eb87b7          	lui	a5,0x51eb8
80003e58:	51f78793          	addi	a5,a5,1311 # 51eb851f <_extram_size+0x4feb851f>
80003e5c:	02f737b3          	mulhu	a5,a4,a5
80003e60:	0067d713          	srli	a4,a5,0x6
80003e64:	002007b7          	lui	a5,0x200
80003e68:	24e7a023          	sw	a4,576(a5) # 200240 <adc_u_midpoint>
    adc_v_midpoint = adc_v_sum / CURRENT_SET_TIME_MS;
80003e6c:	4722                	lw	a4,8(sp)
80003e6e:	51eb87b7          	lui	a5,0x51eb8
80003e72:	51f78793          	addi	a5,a5,1311 # 51eb851f <_extram_size+0x4feb851f>
80003e76:	02f737b3          	mulhu	a5,a4,a5
80003e7a:	0067d713          	srli	a4,a5,0x6
80003e7e:	002007b7          	lui	a5,0x200
80003e82:	24e7a223          	sw	a4,580(a5) # 200244 <adc_v_midpoint>
    printf("ADC Calibration Done: U_mid = %d, V_mid = %d\n", adc_u_midpoint, adc_v_midpoint);
80003e86:	002007b7          	lui	a5,0x200
80003e8a:	2407a703          	lw	a4,576(a5) # 200240 <adc_u_midpoint>
80003e8e:	002007b7          	lui	a5,0x200
80003e92:	2447a783          	lw	a5,580(a5) # 200244 <adc_v_midpoint>
80003e96:	863e                	mv	a2,a5
80003e98:	85ba                	mv	a1,a4
80003e9a:	89818513          	addi	a0,gp,-1896 # 80003130 <.LC2>
80003e9e:	10e020ef          	jal	80005fac <printf>
}
80003ea2:	0001                	nop
80003ea4:	40f2                	lw	ra,28(sp)
80003ea6:	6105                	addi	sp,sp,32
80003ea8:	8082                	ret

Disassembly of section .text.bdc_pwm_init:

80003eaa <bdc_pwm_init>:

/* =======================================================
 * 3. BDC PWM 初始化与占空比设置
 * ======================================================= */
void bdc_pwm_init(uint32_t freq_hz)
{
80003eaa:	7175                	addi	sp,sp,-144
80003eac:	c706                	sw	ra,140(sp)
80003eae:	c62a                	sw	a0,12(sp)
    uint32_t bus_freq = clock_get_frequency(MOTOR_PWM_CLOCK_NAME);
80003eb0:	015207b7          	lui	a5,0x1520
80003eb4:	40078513          	addi	a0,a5,1024 # 1520400 <__SHARE_RAM_segment_end__+0x220400>
80003eb8:	472030ef          	jal	8000732a <clock_get_frequency>
80003ebc:	deaa                	sw	a0,124(sp)
    motor_reload = bus_freq / freq_hz - 1;
80003ebe:	5776                	lw	a4,124(sp)
80003ec0:	47b2                	lw	a5,12(sp)
80003ec2:	02f757b3          	divu	a5,a4,a5
80003ec6:	fff78713          	addi	a4,a5,-1
80003eca:	012007b7          	lui	a5,0x1200
80003ece:	00e7ae23          	sw	a4,28(a5) # 120001c <motor_reload>

    pwmv2_deinit(MOTOR_PWM);
80003ed2:	f0424537          	lui	a0,0xf0424
80003ed6:	3c0040ef          	jal	80008296 <pwmv2_deinit>

    pwmv2_cmp_config_t cmp_cfg[2] = {0};
80003eda:	ca82                	sw	zero,84(sp)
80003edc:	cc82                	sw	zero,88(sp)
80003ede:	ce82                	sw	zero,92(sp)
80003ee0:	d082                	sw	zero,96(sp)
80003ee2:	d282                	sw	zero,100(sp)
80003ee4:	d482                	sw	zero,104(sp)
80003ee6:	d682                	sw	zero,108(sp)
80003ee8:	d882                	sw	zero,112(sp)
    pwmv2_pair_config_t pwm_cfg = {0};
80003eea:	ce02                	sw	zero,28(sp)
80003eec:	d002                	sw	zero,32(sp)
80003eee:	d202                	sw	zero,36(sp)
80003ef0:	d402                	sw	zero,40(sp)
80003ef2:	d602                	sw	zero,44(sp)
80003ef4:	d802                	sw	zero,48(sp)
80003ef6:	da02                	sw	zero,52(sp)
80003ef8:	dc02                	sw	zero,56(sp)
80003efa:	de02                	sw	zero,60(sp)
80003efc:	c082                	sw	zero,64(sp)
80003efe:	c282                	sw	zero,68(sp)
80003f00:	c482                	sw	zero,72(sp)
80003f02:	c682                	sw	zero,76(sp)
80003f04:	c882                	sw	zero,80(sp)

    // 配置比较器参数 (U相 和 V相)
    cmp_cfg[0].cmp = motor_reload; 
80003f06:	012007b7          	lui	a5,0x1200
80003f0a:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80003f0e:	cabe                	sw	a5,84(sp)
    cmp_cfg[0].enable_half_cmp = false;
80003f10:	04010c23          	sb	zero,88(sp)
    cmp_cfg[0].enable_hrcmp = false;
80003f14:	04010ca3          	sb	zero,89(sp)
    cmp_cfg[0].cmp_source = cmp_value_from_shadow_val;
80003f18:	04010d23          	sb	zero,90(sp)
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(1);
80003f1c:	4785                	li	a5,1
80003f1e:	04f10e23          	sb	a5,92(sp)
    cmp_cfg[0].update_trigger = pwm_shadow_register_update_on_reload;
80003f22:	4789                	li	a5,2
80003f24:	04f10f23          	sb	a5,94(sp)
    
    cmp_cfg[1].cmp = motor_reload;
80003f28:	012007b7          	lui	a5,0x1200
80003f2c:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80003f30:	d2be                	sw	a5,100(sp)
    cmp_cfg[1].enable_half_cmp = false;
80003f32:	06010423          	sb	zero,104(sp)
    cmp_cfg[1].enable_hrcmp = false;
80003f36:	060104a3          	sb	zero,105(sp)
    cmp_cfg[1].cmp_source = cmp_value_from_shadow_val;
80003f3a:	06010523          	sb	zero,106(sp)
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(2);
80003f3e:	4789                	li	a5,2
80003f40:	06f10623          	sb	a5,108(sp)
    cmp_cfg[1].update_trigger = pwm_shadow_register_update_on_reload;
80003f44:	4789                	li	a5,2
80003f46:	06f10723          	sb	a5,110(sp)

    pwmv2_get_default_config(&pwm_cfg.pwm[0]);
80003f4a:	087c                	addi	a5,sp,28
80003f4c:	853e                	mv	a0,a5
80003f4e:	6a9020ef          	jal	80006df6 <pwmv2_get_default_config>
    pwmv2_get_default_config(&pwm_cfg.pwm[1]);
80003f52:	087c                	addi	a5,sp,28
80003f54:	07f1                	addi	a5,a5,28
80003f56:	853e                	mv	a0,a5
80003f58:	69f020ef          	jal	80006df6 <pwmv2_get_default_config>
    
    pwm_cfg.pwm[0].enable_output = true;
80003f5c:	4785                	li	a5,1
80003f5e:	00f10e23          	sb	a5,28(sp)
    pwm_cfg.pwm[0].update_trigger = pwm_reload_update_on_reload;
80003f62:	4789                	li	a5,2
80003f64:	02f10323          	sb	a5,38(sp)
    pwm_cfg.pwm[0].dead_zone_in_half_cycle = 100; 
80003f68:	06400793          	li	a5,100
80003f6c:	d83e                	sw	a5,48(sp)
    
    pwm_cfg.pwm[1].enable_output = true;
80003f6e:	4785                	li	a5,1
80003f70:	02f10c23          	sb	a5,56(sp)
    pwm_cfg.pwm[1].update_trigger = pwm_reload_update_on_reload;
80003f74:	4789                	li	a5,2
80003f76:	04f10123          	sb	a5,66(sp)
    pwm_cfg.pwm[1].dead_zone_in_half_cycle = 100; 
80003f7a:	06400793          	li	a5,100
80003f7e:	c6be                	sw	a5,76(sp)

    pwmv2_disable_counter(MOTOR_PWM, pwm_counter_0);
80003f80:	4581                	li	a1,0
80003f82:	f0424537          	lui	a0,0xf0424
80003f86:	36fd                	jal	80003b74 <pwmv2_disable_counter>
    pwmv2_reset_counter(MOTOR_PWM, pwm_counter_0);
80003f88:	4581                	li	a1,0
80003f8a:	f0424537          	lui	a0,0xf0424
80003f8e:	7b5020ef          	jal	80006f42 <pwmv2_reset_counter>
    pwmv2_disable_counter(MOTOR_PWM, pwm_counter_1); 
80003f92:	4585                	li	a1,1
80003f94:	f0424537          	lui	a0,0xf0424
80003f98:	3ef1                	jal	80003b74 <pwmv2_disable_counter>
    pwmv2_reset_counter(MOTOR_PWM, pwm_counter_1);  
80003f9a:	4585                	li	a1,1
80003f9c:	f0424537          	lui	a0,0xf0424
80003fa0:	7a3020ef          	jal	80006f42 <pwmv2_reset_counter>

    // 绑定 U 相 (Channel 0)
    pwmv2_setup_waveform_in_pair(MOTOR_PWM, pwm_channel_0, &pwm_cfg, PWMV2_CMP_INDEX(0), &cmp_cfg[0], 2);
80003fa4:	08d8                	addi	a4,sp,84
80003fa6:	0870                	addi	a2,sp,28
80003fa8:	4789                	li	a5,2
80003faa:	4681                	li	a3,0
80003fac:	4581                	li	a1,0
80003fae:	f0424537          	lui	a0,0xf0424
80003fb2:	522040ef          	jal	800084d4 <pwmv2_setup_waveform_in_pair>
    
    // 绑定 V 相 (Channel 2)
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(3);
80003fb6:	478d                	li	a5,3
80003fb8:	04f10e23          	sb	a5,92(sp)
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(4);
80003fbc:	4791                	li	a5,4
80003fbe:	06f10623          	sb	a5,108(sp)
    pwmv2_setup_waveform_in_pair(MOTOR_PWM, pwm_channel_2, &pwm_cfg, PWMV2_CMP_INDEX(4), &cmp_cfg[0], 2);
80003fc2:	08d8                	addi	a4,sp,84
80003fc4:	0870                	addi	a2,sp,28
80003fc6:	4789                	li	a5,2
80003fc8:	4691                	li	a3,4
80003fca:	4589                	li	a1,2
80003fcc:	f0424537          	lui	a0,0xf0424
80003fd0:	504040ef          	jal	800084d4 <pwmv2_setup_waveform_in_pair>

    // ==========================================
    // 硬件触发 ADC 采样 (绑定到 SHADOW 9)
    // ==========================================
    pwmv2_select_cmp_source(MOTOR_PWM, BOARD_BLDCPWM_CMP_TRIG_CMP, cmp_value_from_shadow_val, PWMV2_SHADOW_INDEX(9));
80003fd4:	46a5                	li	a3,9
80003fd6:	4601                	li	a2,0
80003fd8:	45c1                	li	a1,16
80003fda:	f0424537          	lui	a0,0xf0424
80003fde:	36d1                	jal	80003ba2 <pwmv2_select_cmp_source>
    pwmv2_set_trigout_cmp_index(MOTOR_PWM, BOARD_BLDC_PWM_TRIG_OUT_CHN, BOARD_BLDCPWM_CMP_TRIG_CMP);
80003fe0:	4641                	li	a2,16
80003fe2:	4581                	li	a1,0
80003fe4:	f0424537          	lui	a0,0xf0424
80003fe8:	3c51                	jal	80003a7c <pwmv2_set_trigout_cmp_index>
    pwmv2_cmp_select_counter(MOTOR_PWM, BOARD_BLDCPWM_CMP_TRIG_CMP, pwm_counter_0);
80003fea:	4601                	li	a2,0
80003fec:	45c1                	li	a1,16
80003fee:	f0424537          	lui	a0,0xf0424
80003ff2:	3139                	jal	80003c00 <pwmv2_cmp_select_counter>

    pwmv2_shadow_register_unlock(MOTOR_PWM);
80003ff4:	f0424537          	lui	a0,0xf0424
80003ff8:	34bd                	jal	80003a66 <pwmv2_shadow_register_unlock>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(0), motor_reload, 0, false);
80003ffa:	012007b7          	lui	a5,0x1200
80003ffe:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80004002:	4701                	li	a4,0
80004004:	4681                	li	a3,0
80004006:	863e                	mv	a2,a5
80004008:	4581                	li	a1,0
8000400a:	f0424537          	lui	a0,0xf0424
8000400e:	6ad020ef          	jal	80006eba <pwmv2_set_shadow_val>
    
    // 【已修正】：默认占空比 0，上电瞬间死死拉低(下管导通)，绝不悬空！
    uint32_t turn_on_zero  = motor_reload + 1; 
80004012:	012007b7          	lui	a5,0x1200
80004016:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
8000401a:	0785                	addi	a5,a5,1
8000401c:	dcbe                	sw	a5,120(sp)
    uint32_t turn_off_zero = 0;
8000401e:	da82                	sw	zero,116(sp)
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), turn_on_zero, 0, false); 
80004020:	4701                	li	a4,0
80004022:	4681                	li	a3,0
80004024:	5666                	lw	a2,120(sp)
80004026:	4585                	li	a1,1
80004028:	f0424537          	lui	a0,0xf0424
8000402c:	68f020ef          	jal	80006eba <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), turn_off_zero, 0, false); 
80004030:	4701                	li	a4,0
80004032:	4681                	li	a3,0
80004034:	5656                	lw	a2,116(sp)
80004036:	4589                	li	a1,2
80004038:	f0424537          	lui	a0,0xf0424
8000403c:	67f020ef          	jal	80006eba <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(3), turn_on_zero, 0, false); 
80004040:	4701                	li	a4,0
80004042:	4681                	li	a3,0
80004044:	5666                	lw	a2,120(sp)
80004046:	458d                	li	a1,3
80004048:	f0424537          	lui	a0,0xf0424
8000404c:	66f020ef          	jal	80006eba <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(4), turn_off_zero, 0, false); 
80004050:	4701                	li	a4,0
80004052:	4681                	li	a3,0
80004054:	5656                	lw	a2,116(sp)
80004056:	4591                	li	a1,4
80004058:	f0424537          	lui	a0,0xf0424
8000405c:	65f020ef          	jal	80006eba <pwmv2_set_shadow_val>
    
    // 设置 ADC 触发时刻（设为 1，即 PWM 周期起点的瞬间采样，此时无开关噪声）
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(9), 1, 0, false);
80004060:	4701                	li	a4,0
80004062:	4681                	li	a3,0
80004064:	4605                	li	a2,1
80004066:	45a5                	li	a1,9
80004068:	f0424537          	lui	a0,0xf0424
8000406c:	64f020ef          	jal	80006eba <pwmv2_set_shadow_val>

    pwmv2_shadow_register_lock(MOTOR_PWM);
80004070:	f0424537          	lui	a0,0xf0424
80004074:	5c3020ef          	jal	80006e36 <pwmv2_shadow_register_lock>

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR_PWM, pwm_counter_0, PWMV2_SHADOW_INDEX(0));
80004078:	4601                	li	a2,0
8000407a:	4581                	li	a1,0
8000407c:	f0424537          	lui	a0,0xf0424
80004080:	3ca5                	jal	80003af8 <pwmv2_counter_select_data_offset_from_shadow_value>
    pwmv2_counter_burst_disable(MOTOR_PWM, pwm_counter_0);
80004082:	4581                	li	a1,0
80004084:	f0424537          	lui	a0,0xf0424
80004088:	3c5d                	jal	80003b3e <pwmv2_counter_burst_disable>
    pwmv2_set_reload_update_time(MOTOR_PWM, pwm_counter_0, pwm_reload_update_on_reload);
8000408a:	4609                	li	a2,2
8000408c:	4581                	li	a1,0
8000408e:	f0424537          	lui	a0,0xf0424
80004092:	669020ef          	jal	80006efa <pwmv2_set_reload_update_time>

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR_PWM, pwm_counter_1, PWMV2_SHADOW_INDEX(0));
80004096:	4601                	li	a2,0
80004098:	4585                	li	a1,1
8000409a:	f0424537          	lui	a0,0xf0424
8000409e:	3ca9                	jal	80003af8 <pwmv2_counter_select_data_offset_from_shadow_value>
    pwmv2_counter_burst_disable(MOTOR_PWM, pwm_counter_1);
800040a0:	4585                	li	a1,1
800040a2:	f0424537          	lui	a0,0xf0424
800040a6:	3c61                	jal	80003b3e <pwmv2_counter_burst_disable>
    pwmv2_set_reload_update_time(MOTOR_PWM, pwm_counter_1, pwm_reload_update_on_reload);
800040a8:	4609                	li	a2,2
800040aa:	4585                	li	a1,1
800040ac:	f0424537          	lui	a0,0xf0424
800040b0:	64b020ef          	jal	80006efa <pwmv2_set_reload_update_time>

    pwmv2_issue_shadow_register_lock_event(MOTOR_PWM);
800040b4:	f0424537          	lui	a0,0xf0424
800040b8:	567020ef          	jal	80006e1e <pwmv2_issue_shadow_register_lock_event>
    
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_H);
800040bc:	4581                	li	a1,0
800040be:	f0424537          	lui	a0,0xf0424
800040c2:	3401                	jal	80003ac2 <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_L);
800040c4:	4585                	li	a1,1
800040c6:	f0424537          	lui	a0,0xf0424
800040ca:	3ae5                	jal	80003ac2 <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_H);
800040cc:	4589                	li	a1,2
800040ce:	f0424537          	lui	a0,0xf0424
800040d2:	3ac5                	jal	80003ac2 <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_L);
800040d4:	458d                	li	a1,3
800040d6:	f0424537          	lui	a0,0xf0424
800040da:	32e5                	jal	80003ac2 <pwmv2_disable_software_force>

    // 同步启动 Counter 0 和 Counter 1
    pwmv2_enable_multi_counter_sync(MOTOR_PWM, 0x03);
800040dc:	458d                	li	a1,3
800040de:	f0424537          	lui	a0,0xf0424
800040e2:	56d020ef          	jal	80006e4e <pwmv2_enable_multi_counter_sync>
    pwmv2_start_pwm_output_sync(MOTOR_PWM, 0x03);
800040e6:	458d                	li	a1,3
800040e8:	f0424537          	lui	a0,0xf0424
800040ec:	5a3020ef          	jal	80006e8e <pwmv2_start_pwm_output_sync>
}
800040f0:	0001                	nop
800040f2:	40ba                	lw	ra,140(sp)
800040f4:	6149                	addi	sp,sp,144
800040f6:	8082                	ret

Disassembly of section .text.bdc_set_duty:

800040f8 <bdc_set_duty>:
void bdc_set_duty(float duty_percent)
{
800040f8:	7139                	addi	sp,sp,-64
800040fa:	de06                	sw	ra,60(sp)
800040fc:	e62a                	fsw	fa0,12(sp)
    uint32_t duty_u, duty_v, turn_on, turn_off;

    // 限制最大占空比，预留时间给自举电容充电 (安全范围 -90% 到 90%)
    if (duty_percent > 90.0f) duty_percent = 90.0f;
800040fe:	6732                	flw	fa4,12(sp)
80004100:	8d01a787          	flw	fa5,-1840(gp) # 80003168 <.LC3>
80004104:	a0e797d3          	flt.s	a5,fa5,fa4
80004108:	e391                	bnez	a5,8000410c <.L66>
8000410a:	a021                	j	80004112 <.L62>

8000410c <.L66>:
8000410c:	8d01a787          	flw	fa5,-1840(gp) # 80003168 <.LC3>
80004110:	e63e                	fsw	fa5,12(sp)

80004112 <.L62>:
    if (duty_percent < -90.0f) duty_percent = -90.0f;
80004112:	6732                	flw	fa4,12(sp)
80004114:	8d41a787          	flw	fa5,-1836(gp) # 8000316c <.LC4>
80004118:	a0f717d3          	flt.s	a5,fa4,fa5
8000411c:	e391                	bnez	a5,80004120 <.L67>
8000411e:	a021                	j	80004126 <.L64>

80004120 <.L67>:
80004120:	8d41a787          	flw	fa5,-1836(gp) # 8000316c <.LC4>
80004124:	e63e                	fsw	fa5,12(sp)

80004126 <.L64>:

    // 【核心魔法】：计算双极性 PWM 占比
    // 如果 duty_percent 是 0，U 和 V 都是 50% (压差为0，电机刹车)
    // 如果 duty_percent 是 -15%，U 是 42.5%，V 是 57.5%
    float u_percent = 50.0f + (duty_percent / 2.0f);
80004126:	6732                	flw	fa4,12(sp)
80004128:	8d81a787          	flw	fa5,-1832(gp) # 80003170 <.LC5>
8000412c:	18f77753          	fdiv.s	fa4,fa4,fa5
80004130:	8dc1a787          	flw	fa5,-1828(gp) # 80003174 <.LC6>
80004134:	00f777d3          	fadd.s	fa5,fa4,fa5
80004138:	f63e                	fsw	fa5,44(sp)
    float v_percent = 50.0f - (duty_percent / 2.0f);
8000413a:	6732                	flw	fa4,12(sp)
8000413c:	8d81a787          	flw	fa5,-1832(gp) # 80003170 <.LC5>
80004140:	18f777d3          	fdiv.s	fa5,fa4,fa5
80004144:	8dc1a707          	flw	fa4,-1828(gp) # 80003174 <.LC6>
80004148:	08f777d3          	fsub.s	fa5,fa4,fa5
8000414c:	f43e                	fsw	fa5,40(sp)

    pwmv2_shadow_register_unlock(MOTOR_PWM);
8000414e:	f0424537          	lui	a0,0xf0424
80004152:	3a11                	jal	80003a66 <pwmv2_shadow_register_unlock>

    // 计算并设置 U 相 (Channel 0)
    duty_u = (uint32_t)((motor_reload * u_percent) / 100.0f);
80004154:	012007b7          	lui	a5,0x1200
80004158:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
8000415c:	d017f753          	fcvt.s.wu	fa4,a5
80004160:	77b2                	flw	fa5,44(sp)
80004162:	10f77753          	fmul.s	fa4,fa4,fa5
80004166:	8e01a787          	flw	fa5,-1824(gp) # 80003178 <.LC7>
8000416a:	18f777d3          	fdiv.s	fa5,fa4,fa5
8000416e:	c01797d3          	fcvt.wu.s	a5,fa5,rtz
80004172:	d23e                	sw	a5,36(sp)
    turn_on  = (motor_reload - duty_u) / 2;
80004174:	012007b7          	lui	a5,0x1200
80004178:	01c7a703          	lw	a4,28(a5) # 120001c <motor_reload>
8000417c:	5792                	lw	a5,36(sp)
8000417e:	40f707b3          	sub	a5,a4,a5
80004182:	8385                	srli	a5,a5,0x1
80004184:	d03e                	sw	a5,32(sp)
    turn_off = (motor_reload + duty_u) / 2;
80004186:	012007b7          	lui	a5,0x1200
8000418a:	01c7a703          	lw	a4,28(a5) # 120001c <motor_reload>
8000418e:	5792                	lw	a5,36(sp)
80004190:	97ba                	add	a5,a5,a4
80004192:	8385                	srli	a5,a5,0x1
80004194:	ce3e                	sw	a5,28(sp)
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), turn_on, 0, false);
80004196:	4701                	li	a4,0
80004198:	4681                	li	a3,0
8000419a:	5602                	lw	a2,32(sp)
8000419c:	4585                	li	a1,1
8000419e:	f0424537          	lui	a0,0xf0424
800041a2:	519020ef          	jal	80006eba <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), turn_off, 0, false);
800041a6:	4701                	li	a4,0
800041a8:	4681                	li	a3,0
800041aa:	4672                	lw	a2,28(sp)
800041ac:	4589                	li	a1,2
800041ae:	f0424537          	lui	a0,0xf0424
800041b2:	509020ef          	jal	80006eba <pwmv2_set_shadow_val>

    // 计算并设置 V 相 (Channel 2)
    duty_v = (uint32_t)((motor_reload * v_percent) / 100.0f);
800041b6:	012007b7          	lui	a5,0x1200
800041ba:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
800041be:	d017f753          	fcvt.s.wu	fa4,a5
800041c2:	77a2                	flw	fa5,40(sp)
800041c4:	10f77753          	fmul.s	fa4,fa4,fa5
800041c8:	8e01a787          	flw	fa5,-1824(gp) # 80003178 <.LC7>
800041cc:	18f777d3          	fdiv.s	fa5,fa4,fa5
800041d0:	c01797d3          	fcvt.wu.s	a5,fa5,rtz
800041d4:	cc3e                	sw	a5,24(sp)
    turn_on  = (motor_reload - duty_v) / 2;
800041d6:	012007b7          	lui	a5,0x1200
800041da:	01c7a703          	lw	a4,28(a5) # 120001c <motor_reload>
800041de:	47e2                	lw	a5,24(sp)
800041e0:	40f707b3          	sub	a5,a4,a5
800041e4:	8385                	srli	a5,a5,0x1
800041e6:	d03e                	sw	a5,32(sp)
    turn_off = (motor_reload + duty_v) / 2;
800041e8:	012007b7          	lui	a5,0x1200
800041ec:	01c7a703          	lw	a4,28(a5) # 120001c <motor_reload>
800041f0:	47e2                	lw	a5,24(sp)
800041f2:	97ba                	add	a5,a5,a4
800041f4:	8385                	srli	a5,a5,0x1
800041f6:	ce3e                	sw	a5,28(sp)
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(3), turn_on, 0, false);
800041f8:	4701                	li	a4,0
800041fa:	4681                	li	a3,0
800041fc:	5602                	lw	a2,32(sp)
800041fe:	458d                	li	a1,3
80004200:	f0424537          	lui	a0,0xf0424
80004204:	4b7020ef          	jal	80006eba <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(4), turn_off, 0, false);
80004208:	4701                	li	a4,0
8000420a:	4681                	li	a3,0
8000420c:	4672                	lw	a2,28(sp)
8000420e:	4591                	li	a1,4
80004210:	f0424537          	lui	a0,0xf0424
80004214:	4a7020ef          	jal	80006eba <pwmv2_set_shadow_val>

    // 清理：确保没有任何强制锁定的干扰
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_H);
80004218:	4581                	li	a1,0
8000421a:	f0424537          	lui	a0,0xf0424
8000421e:	3055                	jal	80003ac2 <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_L);
80004220:	4585                	li	a1,1
80004222:	f0424537          	lui	a0,0xf0424
80004226:	3871                	jal	80003ac2 <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_H);
80004228:	4589                	li	a1,2
8000422a:	f0424537          	lui	a0,0xf0424
8000422e:	3851                	jal	80003ac2 <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_L);
80004230:	458d                	li	a1,3
80004232:	f0424537          	lui	a0,0xf0424
80004236:	3071                	jal	80003ac2 <pwmv2_disable_software_force>

    pwmv2_shadow_register_lock(MOTOR_PWM);
80004238:	f0424537          	lui	a0,0xf0424
8000423c:	3fb020ef          	jal	80006e36 <pwmv2_shadow_register_lock>
    pwmv2_issue_shadow_register_lock_event(MOTOR_PWM);
80004240:	f0424537          	lui	a0,0xf0424
80004244:	3db020ef          	jal	80006e1e <pwmv2_issue_shadow_register_lock_event>
}
80004248:	0001                	nop
8000424a:	50f2                	lw	ra,60(sp)
8000424c:	6121                	addi	sp,sp,64
8000424e:	8082                	ret

Disassembly of section .text.main:

80004250 <main>:
float BOC_angle;


int main(void)
{
80004250:	1101                	addi	sp,sp,-32
80004252:	ce06                	sw	ra,28(sp)
    board_init();
80004254:	70a030ef          	jal	8000795e <board_init>
    init_pwm_pins(MOTOR_PWM); 
80004258:	f0424537          	lui	a0,0xf0424
8000425c:	1af030ef          	jal	80007c0a <init_pwm_pins>
    init_adc_bldc_pins();
80004260:	4c4030ef          	jal	80007724 <init_adc_bldc_pins>
    adc_init();
80004264:	3479                	jal	80003cf2 <adc_init>
    qei_init();
80004266:	665020ef          	jal	800070ca <qei_init>
    
    bdc_pwm_init(20000);
8000426a:	6795                	lui	a5,0x5
8000426c:	e2078513          	addi	a0,a5,-480 # 4e20 <__HEAPSIZE__+0xe20>
80004270:	392d                	jal	80003eaa <bdc_pwm_init>
    motor_adc_midpoint();
80004272:	3ebd                	jal	80003df0 <motor_adc_midpoint>


    float target_duty = -15.0f; // 最终目标占空比
80004274:	8e41a787          	flw	fa5,-1820(gp) # 8000317c <.LC8>
80004278:	e43e                	fsw	fa5,8(sp)
    float current_duty = 0.0f;  // 从0开始
8000427a:	c602                	sw	zero,12(sp)
    float step = 0.5f;          // 每次增加的步长
8000427c:	8e81a787          	flw	fa5,-1816(gp) # 80003180 <.LC9>
80004280:	e23e                	fsw	fa5,4(sp)

    while (current_duty > target_duty) {
80004282:	a01d                	j	800042a8 <.L69>

80004284 <.L72>:
        current_duty -= step;   // 因为是负方向，所以减去步长
80004284:	6732                	flw	fa4,12(sp)
80004286:	6792                	flw	fa5,4(sp)
80004288:	08f777d3          	fsub.s	fa5,fa4,fa5
8000428c:	e63e                	fsw	fa5,12(sp)
        if (current_duty < target_duty) {
8000428e:	6732                	flw	fa4,12(sp)
80004290:	67a2                	flw	fa5,8(sp)
80004292:	a0f717d3          	flt.s	a5,fa4,fa5
80004296:	e391                	bnez	a5,8000429a <.L74>
80004298:	a019                	j	8000429e <.L70>

8000429a <.L74>:
            current_duty = target_duty; // 防止超过目标值
8000429a:	67a2                	flw	fa5,8(sp)
8000429c:	e63e                	fsw	fa5,12(sp)

8000429e <.L70>:
        }
        bdc_set_duty(current_duty);
8000429e:	6532                	flw	fa0,12(sp)
800042a0:	3da1                	jal	800040f8 <bdc_set_duty>
        board_delay_ms(10);     // 延时10ms，决定了加速的快慢
800042a2:	4529                	li	a0,10
800042a4:	6d6030ef          	jal	8000797a <board_delay_ms>

800042a8 <.L69>:
    while (current_duty > target_duty) {
800042a8:	6732                	flw	fa4,12(sp)
800042aa:	67a2                	flw	fa5,8(sp)
800042ac:	a0e797d3          	flt.s	a5,fa5,fa4
800042b0:	fbf1                	bnez	a5,80004284 <.L72>

800042b2 <.L73>:
    }

    while (1) {
        bdc_set_duty(-15.0f);    
800042b2:	8e41a787          	flw	fa5,-1820(gp) # 8000317c <.LC8>
800042b6:	20f78553          	fmv.s	fa0,fa5
800042ba:	3d3d                	jal	800040f8 <bdc_set_duty>
        BOC_angle = get_motor_angle();
800042bc:	67b020ef          	jal	80007136 <get_motor_angle>
800042c0:	20a507d3          	fmv.s	fa5,fa0
800042c4:	012007b7          	lui	a5,0x1200
800042c8:	02f7a827          	fsw	fa5,48(a5) # 1200030 <BOC_angle>
        // 因为没接编码器，这里会一直打印同一个值
        printf("%f\n", BOC_angle); 
800042cc:	012007b7          	lui	a5,0x1200
800042d0:	0307a787          	flw	fa5,48(a5) # 1200030 <BOC_angle>
800042d4:	20f78553          	fmv.s	fa0,fa5
800042d8:	740010ef          	jal	80005a18 <__extendsfdf2>
800042dc:	872a                	mv	a4,a0
800042de:	87ae                	mv	a5,a1
800042e0:	863a                	mv	a2,a4
800042e2:	86be                	mv	a3,a5
800042e4:	8c818513          	addi	a0,gp,-1848 # 80003160 <.LC10>
800042e8:	4c5010ef          	jal	80005fac <printf>
                
        board_delay_ms(10); 
800042ec:	4529                	li	a0,10
800042ee:	68c030ef          	jal	8000797a <board_delay_ms>
        bdc_set_duty(-15.0f);    
800042f2:	b7c1                	j	800042b2 <.L73>

Disassembly of section .text._clean_up:

800042f4 <_clean_up>:
#define MAIN_ENTRY main
#endif
extern int MAIN_ENTRY(void);

__attribute__((weak)) void _clean_up(void)
{
800042f4:	7139                	addi	sp,sp,-64

800042f6 <.LBB18>:
 * @brief   Disable IRQ from interrupt controller
 *
 */
ATTR_ALWAYS_INLINE static inline void disable_irq_from_intc(void)
{
    clear_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
800042f6:	28b01793          	bseti	a5,zero,0xb
800042fa:	3047b073          	csrc	mie,a5
}
800042fe:	0001                	nop
80004300:	da02                	sw	zero,52(sp)
80004302:	d802                	sw	zero,48(sp)
80004304:	e40007b7          	lui	a5,0xe4000
80004308:	d63e                	sw	a5,44(sp)
8000430a:	57d2                	lw	a5,52(sp)
8000430c:	d43e                	sw	a5,40(sp)
8000430e:	57c2                	lw	a5,48(sp)
80004310:	d23e                	sw	a5,36(sp)

80004312 <.LBB20>:
                                                           uint32_t target,
                                                           uint32_t threshold)
{
    volatile uint32_t *threshold_ptr = (volatile uint32_t *)(base +
            HPM_PLIC_THRESHOLD_OFFSET +
            (target << HPM_PLIC_THRESHOLD_SHIFT_PER_TARGET));
80004312:	57a2                	lw	a5,40(sp)
80004314:	00c79713          	slli	a4,a5,0xc
            HPM_PLIC_THRESHOLD_OFFSET +
80004318:	57b2                	lw	a5,44(sp)
8000431a:	973e                	add	a4,a4,a5
8000431c:	002007b7          	lui	a5,0x200
80004320:	97ba                	add	a5,a5,a4
    volatile uint32_t *threshold_ptr = (volatile uint32_t *)(base +
80004322:	d03e                	sw	a5,32(sp)
    *threshold_ptr = threshold;
80004324:	5782                	lw	a5,32(sp)
80004326:	5712                	lw	a4,36(sp)
80004328:	c398                	sw	a4,0(a5)
}
8000432a:	0001                	nop

8000432c <.LBE22>:
 * @param[in] threshold Threshold of IRQ can be serviced
 */
ATTR_ALWAYS_INLINE static inline void intc_set_threshold(uint32_t target, uint32_t threshold)
{
    __plic_set_threshold(HPM_PLIC_BASE, target, threshold);
}
8000432c:	0001                	nop

8000432e <.LBB24>:
    /* clean up plic, it will help while debugging */
    disable_irq_from_intc();
    intc_m_set_threshold(0);
    for (uint32_t irq = 0; irq < 128; irq++) {
8000432e:	de02                	sw	zero,60(sp)
80004330:	a82d                	j	8000436a <.L2>

80004332 <.L3>:
80004332:	ce02                	sw	zero,28(sp)
80004334:	57f2                	lw	a5,60(sp)
80004336:	cc3e                	sw	a5,24(sp)
80004338:	e40007b7          	lui	a5,0xe4000
8000433c:	ca3e                	sw	a5,20(sp)
8000433e:	47f2                	lw	a5,28(sp)
80004340:	c83e                	sw	a5,16(sp)
80004342:	47e2                	lw	a5,24(sp)
80004344:	c63e                	sw	a5,12(sp)

80004346 <.LBB25>:
                                                          uint32_t target,
                                                          uint32_t irq)
{
    volatile uint32_t *claim_addr = (volatile uint32_t *)(base +
            HPM_PLIC_CLAIM_OFFSET +
            (target << HPM_PLIC_CLAIM_SHIFT_PER_TARGET));
80004346:	47c2                	lw	a5,16(sp)
80004348:	00c79713          	slli	a4,a5,0xc
            HPM_PLIC_CLAIM_OFFSET +
8000434c:	47d2                	lw	a5,20(sp)
8000434e:	973e                	add	a4,a4,a5
80004350:	002007b7          	lui	a5,0x200
80004354:	0791                	addi	a5,a5,4 # 200004 <adc_buff+0x4>
80004356:	97ba                	add	a5,a5,a4
    volatile uint32_t *claim_addr = (volatile uint32_t *)(base +
80004358:	c43e                	sw	a5,8(sp)
    *claim_addr = irq;
8000435a:	47a2                	lw	a5,8(sp)
8000435c:	4732                	lw	a4,12(sp)
8000435e:	c398                	sw	a4,0(a5)
}
80004360:	0001                	nop

80004362 <.LBE27>:
 *
 */
ATTR_ALWAYS_INLINE static inline void intc_complete_irq(uint32_t target, uint32_t irq)
{
    __plic_complete_irq(HPM_PLIC_BASE, target, irq);
}
80004362:	0001                	nop

80004364 <.LBE25>:
80004364:	57f2                	lw	a5,60(sp)
80004366:	0785                	addi	a5,a5,1
80004368:	de3e                	sw	a5,60(sp)

8000436a <.L2>:
8000436a:	5772                	lw	a4,60(sp)
8000436c:	07f00793          	li	a5,127
80004370:	fce7f1e3          	bgeu	a5,a4,80004332 <.L3>

80004374 <.LBB29>:
        intc_m_complete_irq(irq);
    }
    /* clear any bits left in plic enable register */
    for (uint32_t i = 0; i < 4; i++) {
80004374:	dc02                	sw	zero,56(sp)
80004376:	a821                	j	8000438e <.L4>

80004378 <.L5>:
        *(volatile uint32_t *)(HPM_PLIC_BASE + HPM_PLIC_ENABLE_OFFSET + (i << 2)) = 0;
80004378:	57e2                	lw	a5,56(sp)
8000437a:	00279713          	slli	a4,a5,0x2
8000437e:	e40027b7          	lui	a5,0xe4002
80004382:	97ba                	add	a5,a5,a4
80004384:	0007a023          	sw	zero,0(a5) # e4002000 <__FLASH_segment_end__+0x63002000>
    for (uint32_t i = 0; i < 4; i++) {
80004388:	57e2                	lw	a5,56(sp)
8000438a:	0785                	addi	a5,a5,1
8000438c:	dc3e                	sw	a5,56(sp)

8000438e <.L4>:
8000438e:	5762                	lw	a4,56(sp)
80004390:	478d                	li	a5,3
80004392:	fee7f3e3          	bgeu	a5,a4,80004378 <.L5>

80004396 <.LBE29>:
    }
}
80004396:	0001                	nop
80004398:	0001                	nop
8000439a:	6121                	addi	sp,sp,64
8000439c:	8082                	ret

Disassembly of section .text.syscall_handler:

8000439e <syscall_handler>:
__attribute__((weak)) void swi_isr(void)
{
}

__attribute__((weak)) void syscall_handler(long n, long a0, long a1, long a2, long a3)
{
8000439e:	1101                	addi	sp,sp,-32
800043a0:	ce2a                	sw	a0,28(sp)
800043a2:	cc2e                	sw	a1,24(sp)
800043a4:	ca32                	sw	a2,20(sp)
800043a6:	c836                	sw	a3,16(sp)
800043a8:	c63a                	sw	a4,12(sp)
    (void) n;
    (void) a0;
    (void) a1;
    (void) a2;
    (void) a3;
}
800043aa:	0001                	nop
800043ac:	6105                	addi	sp,sp,32
800043ae:	8082                	ret

Disassembly of section .text.system_init:

800043b0 <system_init>:
#endif
    __plic_set_feature(HPM_PLIC_BASE, plic_feature);
}

__attribute__((weak)) void system_init(void)
{
800043b0:	7179                	addi	sp,sp,-48
800043b2:	d606                	sw	ra,44(sp)

800043b4 <.LBB16>:
#ifndef CONFIG_NOT_ENALBE_ACCESS_TO_CYCLE_CSR
    uint32_t mcounteren = read_csr(CSR_MCOUNTEREN);
800043b4:	306027f3          	csrr	a5,mcounteren
800043b8:	ce3e                	sw	a5,28(sp)
800043ba:	47f2                	lw	a5,28(sp)

800043bc <.LBE16>:
800043bc:	cc3e                	sw	a5,24(sp)
    write_csr(CSR_MCOUNTEREN, mcounteren | 1); /* Enable MCYCLE */
800043be:	47e2                	lw	a5,24(sp)
800043c0:	0017e793          	ori	a5,a5,1
800043c4:	30679073          	csrw	mcounteren,a5
800043c8:	47a1                	li	a5,8
800043ca:	c83e                	sw	a5,16(sp)

800043cc <.LBB17>:
    return read_clear_csr(CSR_MSTATUS, mask);
800043cc:	c602                	sw	zero,12(sp)
800043ce:	47c2                	lw	a5,16(sp)
800043d0:	3007b7f3          	csrrc	a5,mstatus,a5
800043d4:	c63e                	sw	a5,12(sp)
800043d6:	47b2                	lw	a5,12(sp)

800043d8 <.LBE19>:
800043d8:	0001                	nop

800043da <.LBB20>:
    clear_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
800043da:	28b01793          	bseti	a5,zero,0xb
800043de:	3047b073          	csrc	mie,a5
}
800043e2:	0001                	nop

800043e4 <.LBE20>:
    disable_irq_from_intc();
#ifdef USE_S_MODE_IRQ
    disable_s_irq_from_intc();
#endif

    enable_plic_feature();
800043e4:	5cb020ef          	jal	800071ae <enable_plic_feature>

800043e8 <.LBB22>:
    set_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
800043e8:	28b01793          	bseti	a5,zero,0xb
800043ec:	3047a073          	csrs	mie,a5
}
800043f0:	0001                	nop
800043f2:	47a1                	li	a5,8
800043f4:	ca3e                	sw	a5,20(sp)

800043f6 <.LBB24>:
    set_csr(CSR_MSTATUS, mask);
800043f6:	47d2                	lw	a5,20(sp)
800043f8:	3007a073          	csrs	mstatus,a5
}
800043fc:	0001                	nop

800043fe <.LBE24>:
#endif

#if defined(CONFIG_ENABLE_BPOR_RETENTION) && CONFIG_ENABLE_BPOR_RETENTION
    bpor_enable_reg_value_retention(HPM_BPOR);
#endif
}
800043fe:	0001                	nop
80004400:	50b2                	lw	ra,44(sp)
80004402:	6145                	addi	sp,sp,48
80004404:	8082                	ret

Disassembly of section .text.sysctl_resource_target_is_busy:

80004406 <sysctl_resource_target_is_busy>:
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] resource target resource index
 * @return true if target resource is busy
 */
static inline bool sysctl_resource_target_is_busy(SYSCTL_Type *ptr, sysctl_resource_t resource)
{
80004406:	1141                	addi	sp,sp,-16
80004408:	c62a                	sw	a0,12(sp)
8000440a:	87ae                	mv	a5,a1
8000440c:	00f11523          	sh	a5,10(sp)
    return ptr->RESOURCE[resource] & SYSCTL_RESOURCE_LOC_BUSY_MASK;
80004410:	00a15783          	lhu	a5,10(sp)
80004414:	4732                	lw	a4,12(sp)
80004416:	078a                	slli	a5,a5,0x2
80004418:	97ba                	add	a5,a5,a4
8000441a:	4398                	lw	a4,0(a5)
8000441c:	400007b7          	lui	a5,0x40000
80004420:	8ff9                	and	a5,a5,a4
80004422:	00f037b3          	snez	a5,a5
80004426:	0ff7f793          	zext.b	a5,a5
}
8000442a:	853e                	mv	a0,a5
8000442c:	0141                	addi	sp,sp,16
8000442e:	8082                	ret

Disassembly of section .text.sysctl_config_clock:

80004430 <sysctl_config_clock>:
    }
    return status_success;
}

hpm_stat_t sysctl_config_clock(SYSCTL_Type *ptr, clock_node_t node_index, clock_source_t source, uint32_t divide_by)
{
80004430:	7179                	addi	sp,sp,-48
80004432:	d606                	sw	ra,44(sp)
80004434:	c62a                	sw	a0,12(sp)
80004436:	87ae                	mv	a5,a1
80004438:	8732                	mv	a4,a2
8000443a:	c236                	sw	a3,4(sp)
8000443c:	00f105a3          	sb	a5,11(sp)
80004440:	87ba                	mv	a5,a4
80004442:	00f10523          	sb	a5,10(sp)
    uint32_t node = (uint32_t) node_index;
80004446:	00b14783          	lbu	a5,11(sp)
8000444a:	ce3e                	sw	a5,28(sp)
    if (node >= clock_node_adc_start) {
8000444c:	4772                	lw	a4,28(sp)
8000444e:	04800793          	li	a5,72
80004452:	00e7f463          	bgeu	a5,a4,8000445a <.L103>
        return status_invalid_argument;
80004456:	4789                	li	a5,2
80004458:	a095                	j	800044bc <.L104>

8000445a <.L103>:
    }

    if (source >= clock_source_general_source_end) {
8000445a:	00a14703          	lbu	a4,10(sp)
8000445e:	479d                	li	a5,7
80004460:	00e7f463          	bgeu	a5,a4,80004468 <.L105>
        return status_invalid_argument;
80004464:	4789                	li	a5,2
80004466:	a899                	j	800044bc <.L104>

80004468 <.L105>:
    }
    ptr->CLOCK[node] = (ptr->CLOCK[node] & ~(SYSCTL_CLOCK_MUX_MASK | SYSCTL_CLOCK_DIV_MASK)) |
80004468:	4732                	lw	a4,12(sp)
8000446a:	47f2                	lw	a5,28(sp)
8000446c:	60078793          	addi	a5,a5,1536 # 40000600 <_extram_size+0x3e000600>
80004470:	078a                	slli	a5,a5,0x2
80004472:	97ba                	add	a5,a5,a4
80004474:	439c                	lw	a5,0(a5)
80004476:	8007f713          	andi	a4,a5,-2048
        (SYSCTL_CLOCK_MUX_SET(source) | SYSCTL_CLOCK_DIV_SET(divide_by - 1));
8000447a:	00a14783          	lbu	a5,10(sp)
8000447e:	07a2                	slli	a5,a5,0x8
80004480:	7007f693          	andi	a3,a5,1792
80004484:	4792                	lw	a5,4(sp)
80004486:	17fd                	addi	a5,a5,-1
80004488:	0ff7f793          	zext.b	a5,a5
8000448c:	8fd5                	or	a5,a5,a3
    ptr->CLOCK[node] = (ptr->CLOCK[node] & ~(SYSCTL_CLOCK_MUX_MASK | SYSCTL_CLOCK_DIV_MASK)) |
8000448e:	8f5d                	or	a4,a4,a5
80004490:	46b2                	lw	a3,12(sp)
80004492:	47f2                	lw	a5,28(sp)
80004494:	60078793          	addi	a5,a5,1536
80004498:	078a                	slli	a5,a5,0x2
8000449a:	97b6                	add	a5,a5,a3
8000449c:	c398                	sw	a4,0(a5)
    while (sysctl_clock_target_is_busy(ptr, node)) {
8000449e:	0001                	nop

800044a0 <.L106>:
800044a0:	45f2                	lw	a1,28(sp)
800044a2:	4532                	lw	a0,12(sp)
800044a4:	537020ef          	jal	800071da <sysctl_clock_target_is_busy>
800044a8:	87aa                	mv	a5,a0
800044aa:	fbfd                	bnez	a5,800044a0 <.L106>
    }
    if ((node == clock_node_cpu0) || (node == clock_node_cpu1)) {
800044ac:	47f2                	lw	a5,28(sp)
800044ae:	c789                	beqz	a5,800044b8 <.L107>
800044b0:	4772                	lw	a4,28(sp)
800044b2:	4789                	li	a5,2
800044b4:	00f71363          	bne	a4,a5,800044ba <.L108>

800044b8 <.L107>:
        clock_update_core_clock();
800044b8:	2eb9                	jal	80004816 <clock_update_core_clock>

800044ba <.L108>:
    }
    return status_success;
800044ba:	4781                	li	a5,0

800044bc <.L104>:
}
800044bc:	853e                	mv	a0,a5
800044be:	50b2                	lw	ra,44(sp)
800044c0:	6145                	addi	sp,sp,48
800044c2:	8082                	ret

Disassembly of section .text.hpm_csr_get_core_cycle:

800044c4 <hpm_csr_get_core_cycle>:
 *          - in user mode if the device supports M/U mode
 *
 * @return CSR cycle value in 64-bit
 */
static inline uint64_t hpm_csr_get_core_cycle(void)
{
800044c4:	7179                	addi	sp,sp,-48

800044c6 <.LBB2>:
    uint64_t result;
    uint32_t resultl_first = read_csr(CSR_CYCLE);
800044c6:	c0002f73          	rdcycle	t5
800044ca:	d27a                	sw	t5,36(sp)
800044cc:	5f12                	lw	t5,36(sp)

800044ce <.LBE2>:
800044ce:	d07a                	sw	t5,32(sp)

800044d0 <.LBB3>:
    uint32_t resulth = read_csr(CSR_CYCLEH);
800044d0:	c8002f73          	rdcycleh	t5
800044d4:	ce7a                	sw	t5,28(sp)
800044d6:	4f72                	lw	t5,28(sp)

800044d8 <.LBE3>:
800044d8:	cc7a                	sw	t5,24(sp)

800044da <.LBB4>:
    uint32_t resultl_second = read_csr(CSR_CYCLE);
800044da:	c0002f73          	rdcycle	t5
800044de:	ca7a                	sw	t5,20(sp)
800044e0:	4f52                	lw	t5,20(sp)

800044e2 <.LBE4>:
800044e2:	c87a                	sw	t5,16(sp)
    if (resultl_first < resultl_second) {
800044e4:	5f82                	lw	t6,32(sp)
800044e6:	4f42                	lw	t5,16(sp)
800044e8:	03eff263          	bgeu	t6,t5,8000450c <.L2>
        result = ((uint64_t)resulth << 32) | resultl_first; /* if CYCLE didn't roll over, return the value directly */
800044ec:	47e2                	lw	a5,24(sp)
800044ee:	8e3e                	mv	t3,a5
800044f0:	4e81                	li	t4,0
800044f2:	000e1693          	slli	a3,t3,0x0
800044f6:	4601                	li	a2,0
800044f8:	5782                	lw	a5,32(sp)
800044fa:	883e                	mv	a6,a5
800044fc:	4881                	li	a7,0
800044fe:	010667b3          	or	a5,a2,a6
80004502:	d43e                	sw	a5,40(sp)
80004504:	0116e7b3          	or	a5,a3,a7
80004508:	d63e                	sw	a5,44(sp)
8000450a:	a025                	j	80004532 <.L3>

8000450c <.L2>:
    } else {
        resulth = read_csr(CSR_CYCLEH);
8000450c:	c80026f3          	rdcycleh	a3
80004510:	c636                	sw	a3,12(sp)
80004512:	46b2                	lw	a3,12(sp)

80004514 <.LBE5>:
80004514:	cc36                	sw	a3,24(sp)
        result = ((uint64_t)resulth << 32) | resultl_second; /* if CYCLE rolled over, need to get the CYCLEH again */
80004516:	46e2                	lw	a3,24(sp)
80004518:	8336                	mv	t1,a3
8000451a:	4381                	li	t2,0
8000451c:	00031793          	slli	a5,t1,0x0
80004520:	4701                	li	a4,0
80004522:	46c2                	lw	a3,16(sp)
80004524:	8536                	mv	a0,a3
80004526:	4581                	li	a1,0
80004528:	00a766b3          	or	a3,a4,a0
8000452c:	d436                	sw	a3,40(sp)
8000452e:	8fcd                	or	a5,a5,a1
80004530:	d63e                	sw	a5,44(sp)

80004532 <.L3>:
    }
    return result;
80004532:	5722                	lw	a4,40(sp)
80004534:	57b2                	lw	a5,44(sp)
 }
80004536:	853a                	mv	a0,a4
80004538:	85be                	mv	a1,a5
8000453a:	6145                	addi	sp,sp,48
8000453c:	8082                	ret

Disassembly of section .text.get_frequency_for_source:

8000453e <get_frequency_for_source>:
    }
    return clk_freq;
}

uint32_t get_frequency_for_source(clock_source_t source)
{
8000453e:	7179                	addi	sp,sp,-48
80004540:	d606                	sw	ra,44(sp)
80004542:	87aa                	mv	a5,a0
80004544:	00f107a3          	sb	a5,15(sp)
    uint32_t clk_freq = 0UL;
80004548:	ce02                	sw	zero,28(sp)
    switch (source) {
8000454a:	00f14783          	lbu	a5,15(sp)
8000454e:	471d                	li	a4,7
80004550:	08f76763          	bltu	a4,a5,800045de <.L35>
80004554:	00279713          	slli	a4,a5,0x2
80004558:	97418793          	addi	a5,gp,-1676 # 8000320c <.L37>
8000455c:	97ba                	add	a5,a5,a4
8000455e:	439c                	lw	a5,0(a5)
80004560:	8782                	jr	a5

80004562 <.L44>:
    case clock_source_osc0_clk0:
        clk_freq = FREQ_PRESET1_OSC0_CLK0;
80004562:	016e37b7          	lui	a5,0x16e3
80004566:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
8000456a:	ce3e                	sw	a5,28(sp)
        break;
8000456c:	a89d                	j	800045e2 <.L45>

8000456e <.L43>:
    case clock_source_pll0_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll0, pllctlv2_clk0);
8000456e:	4601                	li	a2,0
80004570:	4581                	li	a1,0
80004572:	f40c0537          	lui	a0,0xf40c0
80004576:	13c040ef          	jal	800086b2 <pllctlv2_get_pll_postdiv_freq_in_hz>
8000457a:	ce2a                	sw	a0,28(sp)
        break;
8000457c:	a09d                	j	800045e2 <.L45>

8000457e <.L42>:
    case clock_source_pll0_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll0, pllctlv2_clk1);
8000457e:	4605                	li	a2,1
80004580:	4581                	li	a1,0
80004582:	f40c0537          	lui	a0,0xf40c0
80004586:	12c040ef          	jal	800086b2 <pllctlv2_get_pll_postdiv_freq_in_hz>
8000458a:	ce2a                	sw	a0,28(sp)
        break;
8000458c:	a899                	j	800045e2 <.L45>

8000458e <.L41>:
    case clock_source_pll1_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk0);
8000458e:	4601                	li	a2,0
80004590:	4585                	li	a1,1
80004592:	f40c0537          	lui	a0,0xf40c0
80004596:	11c040ef          	jal	800086b2 <pllctlv2_get_pll_postdiv_freq_in_hz>
8000459a:	ce2a                	sw	a0,28(sp)
        break;
8000459c:	a099                	j	800045e2 <.L45>

8000459e <.L40>:
    case clock_source_pll1_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk1);
8000459e:	4605                	li	a2,1
800045a0:	4585                	li	a1,1
800045a2:	f40c0537          	lui	a0,0xf40c0
800045a6:	10c040ef          	jal	800086b2 <pllctlv2_get_pll_postdiv_freq_in_hz>
800045aa:	ce2a                	sw	a0,28(sp)
        break;
800045ac:	a81d                	j	800045e2 <.L45>

800045ae <.L39>:
    case clock_source_pll1_clk2:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk2);
800045ae:	4609                	li	a2,2
800045b0:	4585                	li	a1,1
800045b2:	f40c0537          	lui	a0,0xf40c0
800045b6:	0fc040ef          	jal	800086b2 <pllctlv2_get_pll_postdiv_freq_in_hz>
800045ba:	ce2a                	sw	a0,28(sp)
        break;
800045bc:	a01d                	j	800045e2 <.L45>

800045be <.L38>:
    case clock_source_pll2_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll2, pllctlv2_clk0);
800045be:	4601                	li	a2,0
800045c0:	4589                	li	a1,2
800045c2:	f40c0537          	lui	a0,0xf40c0
800045c6:	0ec040ef          	jal	800086b2 <pllctlv2_get_pll_postdiv_freq_in_hz>
800045ca:	ce2a                	sw	a0,28(sp)
        break;
800045cc:	a819                	j	800045e2 <.L45>

800045ce <.L36>:
    case clock_source_pll2_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll2, pllctlv2_clk1);
800045ce:	4605                	li	a2,1
800045d0:	4589                	li	a1,2
800045d2:	f40c0537          	lui	a0,0xf40c0
800045d6:	0dc040ef          	jal	800086b2 <pllctlv2_get_pll_postdiv_freq_in_hz>
800045da:	ce2a                	sw	a0,28(sp)
        break;
800045dc:	a019                	j	800045e2 <.L45>

800045de <.L35>:
    default:
        clk_freq = 0UL;
800045de:	ce02                	sw	zero,28(sp)
        break;
800045e0:	0001                	nop

800045e2 <.L45>:
    }

    return clk_freq;
800045e2:	47f2                	lw	a5,28(sp)
}
800045e4:	853e                	mv	a0,a5
800045e6:	50b2                	lw	ra,44(sp)
800045e8:	6145                	addi	sp,sp,48
800045ea:	8082                	ret

Disassembly of section .text.get_frequency_for_ip_in_common_group:

800045ec <get_frequency_for_ip_in_common_group>:

static uint32_t get_frequency_for_ip_in_common_group(clock_node_t node)
{
800045ec:	7139                	addi	sp,sp,-64
800045ee:	de06                	sw	ra,60(sp)
800045f0:	87aa                	mv	a5,a0
800045f2:	00f107a3          	sb	a5,15(sp)
    uint32_t clk_freq = 0UL;
800045f6:	d602                	sw	zero,44(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(node);
800045f8:	00f14783          	lbu	a5,15(sp)
800045fc:	d43e                	sw	a5,40(sp)

    if (node_or_instance < clock_node_end) {
800045fe:	5722                	lw	a4,40(sp)
80004600:	04e00793          	li	a5,78
80004604:	04e7e563          	bltu	a5,a4,8000464e <.L48>

80004608 <.LBB6>:
        uint32_t clk_node = (uint32_t) node_or_instance;
80004608:	57a2                	lw	a5,40(sp)
8000460a:	d23e                	sw	a5,36(sp)

        uint32_t clk_div = 1UL + SYSCTL_CLOCK_DIV_GET(HPM_SYSCTL->CLOCK[clk_node]);
8000460c:	f4000737          	lui	a4,0xf4000
80004610:	5792                	lw	a5,36(sp)
80004612:	60078793          	addi	a5,a5,1536
80004616:	078a                	slli	a5,a5,0x2
80004618:	97ba                	add	a5,a5,a4
8000461a:	439c                	lw	a5,0(a5)
8000461c:	0ff7f793          	zext.b	a5,a5
80004620:	0785                	addi	a5,a5,1
80004622:	d03e                	sw	a5,32(sp)
        clock_source_t clk_mux = (clock_source_t) SYSCTL_CLOCK_MUX_GET(HPM_SYSCTL->CLOCK[clk_node]);
80004624:	f4000737          	lui	a4,0xf4000
80004628:	5792                	lw	a5,36(sp)
8000462a:	60078793          	addi	a5,a5,1536
8000462e:	078a                	slli	a5,a5,0x2
80004630:	97ba                	add	a5,a5,a4
80004632:	439c                	lw	a5,0(a5)
80004634:	83a1                	srli	a5,a5,0x8
80004636:	8b9d                	andi	a5,a5,7
80004638:	00f10fa3          	sb	a5,31(sp)
        clk_freq = get_frequency_for_source(clk_mux) / clk_div;
8000463c:	01f14783          	lbu	a5,31(sp)
80004640:	853e                	mv	a0,a5
80004642:	3df5                	jal	8000453e <get_frequency_for_source>
80004644:	872a                	mv	a4,a0
80004646:	5782                	lw	a5,32(sp)
80004648:	02f757b3          	divu	a5,a4,a5
8000464c:	d63e                	sw	a5,44(sp)

8000464e <.L48>:
    }
    return clk_freq;
8000464e:	57b2                	lw	a5,44(sp)
}
80004650:	853e                	mv	a0,a5
80004652:	50f2                	lw	ra,60(sp)
80004654:	6121                	addi	sp,sp,64
80004656:	8082                	ret

Disassembly of section .text.get_frequency_for_i2s:

80004658 <get_frequency_for_i2s>:
    }
    return clk_freq;
}

static uint32_t get_frequency_for_i2s(uint32_t instance)
{
80004658:	7179                	addi	sp,sp,-48
8000465a:	d606                	sw	ra,44(sp)
8000465c:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
8000465e:	ce02                	sw	zero,28(sp)
    clock_node_t node;
    uint32_t mux_in_reg;

    if (instance < I2S_INSTANCE_NUM) {
80004660:	4732                	lw	a4,12(sp)
80004662:	4785                	li	a5,1
80004664:	04e7e763          	bltu	a5,a4,800046b2 <.L56>
        mux_in_reg = SYSCTL_I2SCLK_MUX_GET(HPM_SYSCTL->I2SCLK[instance]);
80004668:	f4000737          	lui	a4,0xf4000
8000466c:	47b2                	lw	a5,12(sp)
8000466e:	70478793          	addi	a5,a5,1796
80004672:	078a                	slli	a5,a5,0x2
80004674:	97ba                	add	a5,a5,a4
80004676:	439c                	lw	a5,0(a5)
80004678:	83a1                	srli	a5,a5,0x8
8000467a:	8b85                	andi	a5,a5,1
8000467c:	ca3e                	sw	a5,20(sp)
        if (mux_in_reg == 0) {
8000467e:	47d2                	lw	a5,20(sp)
80004680:	eb89                	bnez	a5,80004692 <.L57>
            node = clock_node_aud0 + instance;
80004682:	47b2                	lw	a5,12(sp)
80004684:	0ff7f793          	zext.b	a5,a5
80004688:	03578793          	addi	a5,a5,53
8000468c:	00f10da3          	sb	a5,27(sp)
80004690:	a821                	j	800046a8 <.L58>

80004692 <.L57>:
        } else if (instance == 0) {
80004692:	47b2                	lw	a5,12(sp)
80004694:	e791                	bnez	a5,800046a0 <.L59>
            node = clock_node_aud1;
80004696:	03600793          	li	a5,54
8000469a:	00f10da3          	sb	a5,27(sp)
8000469e:	a029                	j	800046a8 <.L58>

800046a0 <.L59>:
        } else {
            node = clock_node_aud0;
800046a0:	03500793          	li	a5,53
800046a4:	00f10da3          	sb	a5,27(sp)

800046a8 <.L58>:
        }
        clk_freq = get_frequency_for_ip_in_common_group(node);
800046a8:	01b14783          	lbu	a5,27(sp)
800046ac:	853e                	mv	a0,a5
800046ae:	3f3d                	jal	800045ec <get_frequency_for_ip_in_common_group>
800046b0:	ce2a                	sw	a0,28(sp)

800046b2 <.L56>:
    }

    return clk_freq;
800046b2:	47f2                	lw	a5,28(sp)
}
800046b4:	853e                	mv	a0,a5
800046b6:	50b2                	lw	ra,44(sp)
800046b8:	6145                	addi	sp,sp,48
800046ba:	8082                	ret

Disassembly of section .text.clock_set_adc_source:

800046bc <clock_set_adc_source>:
    }
    return clk_divider;
}

hpm_stat_t clock_set_adc_source(clock_name_t clock_name, clk_src_t src)
{
800046bc:	1101                	addi	sp,sp,-32
800046be:	c62a                	sw	a0,12(sp)
800046c0:	87ae                	mv	a5,a1
800046c2:	00f105a3          	sb	a5,11(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
800046c6:	47b2                	lw	a5,12(sp)
800046c8:	83a1                	srli	a5,a5,0x8
800046ca:	0ff7f793          	zext.b	a5,a5
800046ce:	ce3e                	sw	a5,28(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
800046d0:	47b2                	lw	a5,12(sp)
800046d2:	0ff7f793          	zext.b	a5,a5
800046d6:	cc3e                	sw	a5,24(sp)

    if ((clk_src_type != CLK_SRC_GROUP_ADC) || (node_or_instance >= ADC_INSTANCE_NUM)) {
800046d8:	4772                	lw	a4,28(sp)
800046da:	4785                	li	a5,1
800046dc:	00f71663          	bne	a4,a5,800046e8 <.L107>
800046e0:	4762                	lw	a4,24(sp)
800046e2:	478d                	li	a5,3
800046e4:	00e7f663          	bgeu	a5,a4,800046f0 <.L108>

800046e8 <.L107>:
        return status_clk_invalid;
800046e8:	6795                	lui	a5,0x5
800046ea:	5f278793          	addi	a5,a5,1522 # 55f2 <__HEAPSIZE__+0x15f2>
800046ee:	a899                	j	80004744 <.L109>

800046f0 <.L108>:
    }

    if ((src < clk_adc_src_ana0) || (src > clk_adc_src_ahb0)) {
800046f0:	00b14703          	lbu	a4,11(sp)
800046f4:	47bd                	li	a5,15
800046f6:	00e7f763          	bgeu	a5,a4,80004704 <.L110>
800046fa:	00b14703          	lbu	a4,11(sp)
800046fe:	47c5                	li	a5,17
80004700:	00e7f663          	bgeu	a5,a4,8000470c <.L111>

80004704 <.L110>:
        return status_clk_src_invalid;
80004704:	6795                	lui	a5,0x5
80004706:	5f178793          	addi	a5,a5,1521 # 55f1 <__HEAPSIZE__+0x15f1>
8000470a:	a82d                	j	80004744 <.L109>

8000470c <.L111>:
    }

    uint32_t clk_src_index = GET_CLK_SRC_INDEX(src);
8000470c:	00b14783          	lbu	a5,11(sp)
80004710:	8bbd                	andi	a5,a5,15
80004712:	ca3e                	sw	a5,20(sp)
    HPM_SYSCTL->ADCCLK[node_or_instance] =
            (HPM_SYSCTL->ADCCLK[node_or_instance] & ~SYSCTL_ADCCLK_MUX_MASK) | SYSCTL_ADCCLK_MUX_SET(clk_src_index);
80004714:	f4000737          	lui	a4,0xf4000
80004718:	47e2                	lw	a5,24(sp)
8000471a:	70078793          	addi	a5,a5,1792
8000471e:	078a                	slli	a5,a5,0x2
80004720:	97ba                	add	a5,a5,a4
80004722:	439c                	lw	a5,0(a5)
80004724:	eff7f713          	andi	a4,a5,-257
80004728:	47d2                	lw	a5,20(sp)
8000472a:	07a2                	slli	a5,a5,0x8
8000472c:	1007f793          	andi	a5,a5,256
    HPM_SYSCTL->ADCCLK[node_or_instance] =
80004730:	f40006b7          	lui	a3,0xf4000
            (HPM_SYSCTL->ADCCLK[node_or_instance] & ~SYSCTL_ADCCLK_MUX_MASK) | SYSCTL_ADCCLK_MUX_SET(clk_src_index);
80004734:	8f5d                	or	a4,a4,a5
    HPM_SYSCTL->ADCCLK[node_or_instance] =
80004736:	47e2                	lw	a5,24(sp)
80004738:	70078793          	addi	a5,a5,1792
8000473c:	078a                	slli	a5,a5,0x2
8000473e:	97b6                	add	a5,a5,a3
80004740:	c398                	sw	a4,0(a5)

    return status_success;
80004742:	4781                	li	a5,0

80004744 <.L109>:
}
80004744:	853e                	mv	a0,a5
80004746:	6105                	addi	sp,sp,32
80004748:	8082                	ret

Disassembly of section .text.clock_add_to_group:

8000474a <clock_add_to_group>:
{
    switch_ip_clock(clock_name, CLOCK_OFF);
}

void clock_add_to_group(clock_name_t clock_name, uint32_t group)
{
8000474a:	7179                	addi	sp,sp,-48
8000474c:	d606                	sw	ra,44(sp)
8000474e:	c62a                	sw	a0,12(sp)
80004750:	c42e                	sw	a1,8(sp)
    uint32_t resource = GET_CLK_RESOURCE_FROM_NAME(clock_name);
80004752:	47b2                	lw	a5,12(sp)
80004754:	83c1                	srli	a5,a5,0x10
80004756:	ce3e                	sw	a5,28(sp)

    if (resource < sysctl_resource_end) {
80004758:	4772                	lw	a4,28(sp)
8000475a:	17b00793          	li	a5,379
8000475e:	00e7ef63          	bltu	a5,a4,8000477c <.L155>
        sysctl_enable_group_resource(HPM_SYSCTL, group, resource, true);
80004762:	47a2                	lw	a5,8(sp)
80004764:	0ff7f793          	zext.b	a5,a5
80004768:	4772                	lw	a4,28(sp)
8000476a:	08074733          	zext.h	a4,a4
8000476e:	4685                	li	a3,1
80004770:	863a                	mv	a2,a4
80004772:	85be                	mv	a1,a5
80004774:	f4000537          	lui	a0,0xf4000
80004778:	28b020ef          	jal	80007202 <sysctl_enable_group_resource>

8000477c <.L155>:
    }
}
8000477c:	0001                	nop
8000477e:	50b2                	lw	ra,44(sp)
80004780:	6145                	addi	sp,sp,48
80004782:	8082                	ret

Disassembly of section .text.clock_cpu_delay_ms:

80004784 <clock_cpu_delay_ms>:
    while (hpm_csr_get_core_cycle() < expected_ticks) {
    }
}

void clock_cpu_delay_ms(uint32_t ms)
{
80004784:	715d                	addi	sp,sp,-80
80004786:	c686                	sw	ra,76(sp)
80004788:	c4a2                	sw	s0,72(sp)
8000478a:	c2a6                	sw	s1,68(sp)
8000478c:	c0ca                	sw	s2,64(sp)
8000478e:	de4e                	sw	s3,60(sp)
80004790:	dc52                	sw	s4,56(sp)
80004792:	da56                	sw	s5,52(sp)
80004794:	d85a                	sw	s6,48(sp)
80004796:	d65e                	sw	s7,44(sp)
80004798:	c62a                	sw	a0,12(sp)
    uint64_t expected_ticks = hpm_csr_get_core_cycle() + (uint64_t)clock_get_core_clock_ticks_per_ms() * (uint64_t)ms;
8000479a:	332d                	jal	800044c4 <hpm_csr_get_core_cycle>
8000479c:	8b2a                	mv	s6,a0
8000479e:	8bae                	mv	s7,a1
800047a0:	659020ef          	jal	800075f8 <clock_get_core_clock_ticks_per_ms>
800047a4:	87aa                	mv	a5,a0
800047a6:	8a3e                	mv	s4,a5
800047a8:	4a81                	li	s5,0
800047aa:	47b2                	lw	a5,12(sp)
800047ac:	893e                	mv	s2,a5
800047ae:	4981                	li	s3,0
800047b0:	032a8733          	mul	a4,s5,s2
800047b4:	034987b3          	mul	a5,s3,s4
800047b8:	97ba                	add	a5,a5,a4
800047ba:	032a0733          	mul	a4,s4,s2
800047be:	032a34b3          	mulhu	s1,s4,s2
800047c2:	843a                	mv	s0,a4
800047c4:	97a6                	add	a5,a5,s1
800047c6:	84be                	mv	s1,a5
800047c8:	008b0733          	add	a4,s6,s0
800047cc:	86ba                	mv	a3,a4
800047ce:	0166b6b3          	sltu	a3,a3,s6
800047d2:	009b87b3          	add	a5,s7,s1
800047d6:	96be                	add	a3,a3,a5
800047d8:	87b6                	mv	a5,a3
800047da:	cc3a                	sw	a4,24(sp)
800047dc:	ce3e                	sw	a5,28(sp)
    while (hpm_csr_get_core_cycle() < expected_ticks) {
800047de:	0001                	nop

800047e0 <.L179>:
800047e0:	31d5                	jal	800044c4 <hpm_csr_get_core_cycle>
800047e2:	872a                	mv	a4,a0
800047e4:	87ae                	mv	a5,a1
800047e6:	46f2                	lw	a3,28(sp)
800047e8:	863e                	mv	a2,a5
800047ea:	fed66be3          	bltu	a2,a3,800047e0 <.L179>
800047ee:	46f2                	lw	a3,28(sp)
800047f0:	863e                	mv	a2,a5
800047f2:	00c69663          	bne	a3,a2,800047fe <.L181>
800047f6:	46e2                	lw	a3,24(sp)
800047f8:	87ba                	mv	a5,a4
800047fa:	fed7e3e3          	bltu	a5,a3,800047e0 <.L179>

800047fe <.L181>:
    }
}
800047fe:	0001                	nop
80004800:	40b6                	lw	ra,76(sp)
80004802:	4426                	lw	s0,72(sp)
80004804:	4496                	lw	s1,68(sp)
80004806:	4906                	lw	s2,64(sp)
80004808:	59f2                	lw	s3,60(sp)
8000480a:	5a62                	lw	s4,56(sp)
8000480c:	5ad2                	lw	s5,52(sp)
8000480e:	5b42                	lw	s6,48(sp)
80004810:	5bb2                	lw	s7,44(sp)
80004812:	6161                	addi	sp,sp,80
80004814:	8082                	ret

Disassembly of section .text.clock_update_core_clock:

80004816 <clock_update_core_clock>:

void clock_update_core_clock(void)
{
80004816:	1101                	addi	sp,sp,-32
80004818:	ce06                	sw	ra,28(sp)

8000481a <.LBB14>:
    uint32_t hart_id = read_csr(CSR_MHARTID);
8000481a:	f14027f3          	csrr	a5,mhartid
8000481e:	c63e                	sw	a5,12(sp)
80004820:	47b2                	lw	a5,12(sp)

80004822 <.LBE14>:
80004822:	c43e                	sw	a5,8(sp)
    clock_name_t cpu_clk_name = (hart_id == 1U) ? clock_cpu1 : clock_cpu0;
80004824:	4722                	lw	a4,8(sp)
80004826:	4785                	li	a5,1
80004828:	00f71663          	bne	a4,a5,80004834 <.L183>
8000482c:	000807b7          	lui	a5,0x80
80004830:	0789                	addi	a5,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80004832:	a011                	j	80004836 <.L184>

80004834 <.L183>:
80004834:	4781                	li	a5,0

80004836 <.L184>:
80004836:	c23e                	sw	a5,4(sp)
    hpm_core_clock = clock_get_frequency(cpu_clk_name);
80004838:	4512                	lw	a0,4(sp)
8000483a:	2f1020ef          	jal	8000732a <clock_get_frequency>
8000483e:	872a                	mv	a4,a0
80004840:	012007b7          	lui	a5,0x1200
80004844:	02e7a023          	sw	a4,32(a5) # 1200020 <hpm_core_clock>
}
80004848:	0001                	nop
8000484a:	40f2                	lw	ra,28(sp)
8000484c:	6105                	addi	sp,sp,32
8000484e:	8082                	ret

Disassembly of section .text.l1c_dc_enable:

80004850 <l1c_dc_enable>:
    }
#endif
}

void l1c_dc_enable(void)
{
80004850:	1101                	addi	sp,sp,-32
80004852:	ce06                	sw	ra,28(sp)

80004854 <.LBB48>:
#endif

/* get cache control register value */
ATTR_ALWAYS_INLINE static inline uint32_t l1c_get_control(void)
{
    return read_csr(CSR_MCACHE_CTL);
80004854:	7ca027f3          	csrr	a5,0x7ca
80004858:	c63e                	sw	a5,12(sp)
8000485a:	47b2                	lw	a5,12(sp)

8000485c <.LBE52>:
8000485c:	0001                	nop

8000485e <.LBE50>:
}

ATTR_ALWAYS_INLINE static inline bool l1c_dc_is_enabled(void)
{
    return l1c_get_control() & HPM_MCACHE_CTL_DC_EN_MASK;
8000485e:	8b89                	andi	a5,a5,2
80004860:	00f037b3          	snez	a5,a5
80004864:	0ff7f793          	zext.b	a5,a5

80004868 <.LBE48>:
    if (!l1c_dc_is_enabled()) {
80004868:	0017c793          	xori	a5,a5,1
8000486c:	0ff7f793          	zext.b	a5,a5
80004870:	c791                	beqz	a5,8000487c <.L11>
#ifdef L1C_DC_DISABLE_WRITEAROUND_ON_ENABLE
        l1c_dc_disable_writearound();
#else
        l1c_dc_enable_writearound();
80004872:	2081                	jal	800048b2 <l1c_dc_enable_writearound>
#endif
        set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DPREF_EN_MASK | HPM_MCACHE_CTL_DC_EN_MASK);
80004874:	40200793          	li	a5,1026
80004878:	7ca7a073          	csrs	0x7ca,a5

8000487c <.L11>:
    }
}
8000487c:	0001                	nop
8000487e:	40f2                	lw	ra,28(sp)
80004880:	6105                	addi	sp,sp,32
80004882:	8082                	ret

Disassembly of section .text.l1c_ic_enable:

80004884 <l1c_ic_enable>:
        clear_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DC_EN_MASK);
    }
}

void l1c_ic_enable(void)
{
80004884:	1141                	addi	sp,sp,-16

80004886 <.LBB58>:
    return read_csr(CSR_MCACHE_CTL);
80004886:	7ca027f3          	csrr	a5,0x7ca
8000488a:	c63e                	sw	a5,12(sp)
8000488c:	47b2                	lw	a5,12(sp)

8000488e <.LBE62>:
8000488e:	0001                	nop

80004890 <.LBE60>:
}

ATTR_ALWAYS_INLINE static inline bool l1c_ic_is_enabled(void)
{
    return l1c_get_control() & HPM_MCACHE_CTL_IC_EN_MASK;
80004890:	8b85                	andi	a5,a5,1
80004892:	00f037b3          	snez	a5,a5
80004896:	0ff7f793          	zext.b	a5,a5

8000489a <.LBE58>:
    if (!l1c_ic_is_enabled()) {
8000489a:	0017c793          	xori	a5,a5,1
8000489e:	0ff7f793          	zext.b	a5,a5
800048a2:	c789                	beqz	a5,800048ac <.L21>
        set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_IPREF_EN_MASK
800048a4:	30100793          	li	a5,769
800048a8:	7ca7a073          	csrs	0x7ca,a5

800048ac <.L21>:
                              | HPM_MCACHE_CTL_CCTL_SUEN_MASK
                              | HPM_MCACHE_CTL_IC_EN_MASK);
    }
}
800048ac:	0001                	nop
800048ae:	0141                	addi	sp,sp,16
800048b0:	8082                	ret

Disassembly of section .text.l1c_dc_enable_writearound:

800048b2 <l1c_dc_enable_writearound>:
    l1c_op(HPM_L1C_CCTL_CMD_L1I_VA_UNLOCK, address, size);
}

void l1c_dc_enable_writearound(void)
{
    set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DC_WAROUND_MASK);
800048b2:	6799                	lui	a5,0x6
800048b4:	7ca7a073          	csrs	0x7ca,a5
}
800048b8:	0001                	nop
800048ba:	8082                	ret

Disassembly of section .text.sysctl_clock_set_preset:

800048bc <sysctl_clock_set_preset>:
 *
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] preset preset
 */
static inline void sysctl_clock_set_preset(SYSCTL_Type *ptr, sysctl_preset_t preset)
{
800048bc:	1141                	addi	sp,sp,-16
800048be:	c62a                	sw	a0,12(sp)
800048c0:	87ae                	mv	a5,a1
800048c2:	00f105a3          	sb	a5,11(sp)
    ptr->GLOBAL00 = (ptr->GLOBAL00 & ~SYSCTL_GLOBAL00_MUX_MASK) | SYSCTL_GLOBAL00_MUX_SET(preset);
800048c6:	4732                	lw	a4,12(sp)
800048c8:	6789                	lui	a5,0x2
800048ca:	97ba                	add	a5,a5,a4
800048cc:	439c                	lw	a5,0(a5)
800048ce:	f007f713          	andi	a4,a5,-256
800048d2:	00b14783          	lbu	a5,11(sp)
800048d6:	8f5d                	or	a4,a4,a5
800048d8:	46b2                	lw	a3,12(sp)
800048da:	6789                	lui	a5,0x2
800048dc:	97b6                	add	a5,a5,a3
800048de:	c398                	sw	a4,0(a5)
}
800048e0:	0001                	nop
800048e2:	0141                	addi	sp,sp,16
800048e4:	8082                	ret

Disassembly of section .text.pllctlv2_xtal_set_rampup_time:

800048e6 <pllctlv2_xtal_set_rampup_time>:
 * @param [in] ptr Base address of the PLLCTLV2 peripheral
 * @param [in] rc24m_cycles Number of RC24M clock cycles for the ramp-up period
 * @note The ramp-up time affects how quickly the crystal oscillator reaches stable operation
 */
static inline void pllctlv2_xtal_set_rampup_time(PLLCTLV2_Type *ptr, uint32_t rc24m_cycles)
{
800048e6:	1141                	addi	sp,sp,-16
800048e8:	c62a                	sw	a0,12(sp)
800048ea:	c42e                	sw	a1,8(sp)
    ptr->XTAL = (ptr->XTAL & ~PLLCTLV2_XTAL_RAMP_TIME_MASK) | PLLCTLV2_XTAL_RAMP_TIME_SET(rc24m_cycles);
800048ec:	47b2                	lw	a5,12(sp)
800048ee:	4398                	lw	a4,0(a5)
800048f0:	fff007b7          	lui	a5,0xfff00
800048f4:	8f7d                	and	a4,a4,a5
800048f6:	46a2                	lw	a3,8(sp)
800048f8:	001007b7          	lui	a5,0x100
800048fc:	17fd                	addi	a5,a5,-1 # fffff <__AXI_SRAM_segment_size__+0x7ffff>
800048fe:	8ff5                	and	a5,a5,a3
80004900:	8f5d                	or	a4,a4,a5
80004902:	47b2                	lw	a5,12(sp)
80004904:	c398                	sw	a4,0(a5)
}
80004906:	0001                	nop
80004908:	0141                	addi	sp,sp,16
8000490a:	8082                	ret

Disassembly of section .text.board_print_banner:

8000490c <board_print_banner>:
    init_uart_pins(ptr);
    board_init_uart_clock(ptr);
}

void board_print_banner(void)
{
8000490c:	d8010113          	addi	sp,sp,-640
80004910:	26112e23          	sw	ra,636(sp)
    const uint8_t banner[] = { "\n\
80004914:	d6c18713          	addi	a4,gp,-660 # 80003604 <.LC14>
80004918:	878a                	mv	a5,sp
8000491a:	86ba                	mv	a3,a4
8000491c:	26f00713          	li	a4,623
80004920:	863a                	mv	a2,a4
80004922:	85b6                	mv	a1,a3
80004924:	853e                	mv	a0,a5
80004926:	376010ef          	jal	80005c9c <memcpy>
\\__|  \\__|\\__|      \\__|     \\__|\\__| \\_______|\\__|       \\______/\n\
----------------------------------------------------------------------\n" };
#ifdef SDK_VERSION_STRING
    printf("hpm_sdk: %s\n", SDK_VERSION_STRING);
#endif
    printf("%s", banner);
8000492a:	878a                	mv	a5,sp
8000492c:	85be                	mv	a1,a5
8000492e:	d6818513          	addi	a0,gp,-664 # 80003600 <.LC15>
80004932:	67a010ef          	jal	80005fac <printf>
}
80004936:	0001                	nop
80004938:	27c12083          	lw	ra,636(sp)
8000493c:	28010113          	addi	sp,sp,640
80004940:	8082                	ret

Disassembly of section .text.board_init_clock:

80004942 <board_init_clock>:

    pmp_config(&pmp_entry[0], index);
}

void board_init_clock(void)
{
80004942:	1101                	addi	sp,sp,-32
80004944:	ce06                	sw	ra,28(sp)
    uint32_t cpu0_freq = clock_get_frequency(clock_cpu0);
80004946:	4501                	li	a0,0
80004948:	1e3020ef          	jal	8000732a <clock_get_frequency>
8000494c:	c62a                	sw	a0,12(sp)
    if (cpu0_freq == PLLCTL_SOC_PLL_REFCLK_FREQ) {
8000494e:	4732                	lw	a4,12(sp)
80004950:	016e37b7          	lui	a5,0x16e3
80004954:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80004958:	00f71d63          	bne	a4,a5,80004972 <.L134>
        /* Configure the External OSC ramp-up time: ~9ms */
        pllctlv2_xtal_set_rampup_time(HPM_PLLCTLV2, 32ul * 1000ul * 9u);
8000495c:	000467b7          	lui	a5,0x46
80004960:	50078593          	addi	a1,a5,1280 # 46500 <__DLM_segment_size__+0x6500>
80004964:	f40c0537          	lui	a0,0xf40c0
80004968:	3fbd                	jal	800048e6 <pllctlv2_xtal_set_rampup_time>

        /* select clock setting preset1 */
        sysctl_clock_set_preset(HPM_SYSCTL, 2);
8000496a:	4589                	li	a1,2
8000496c:	f4000537          	lui	a0,0xf4000
80004970:	37b1                	jal	800048bc <sysctl_clock_set_preset>

80004972 <.L134>:
    }
    /* Add Clocks to group 0 */
    clock_add_to_group(clock_cpu0, 0);
80004972:	4581                	li	a1,0
80004974:	4501                	li	a0,0
80004976:	3bd1                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_mchtmr0, 0);
80004978:	4581                	li	a1,0
8000497a:	010607b7          	lui	a5,0x1060
8000497e:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
80004982:	33e1                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_ahb0, 0);
80004984:	4581                	li	a1,0
80004986:	010007b7          	lui	a5,0x1000
8000498a:	00478513          	addi	a0,a5,4 # 1000004 <_flash_size+0x4>
8000498e:	3b75                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_axif, 0);
80004990:	4581                	li	a1,0
80004992:	77c1                	lui	a5,0xffff0
80004994:	00578513          	addi	a0,a5,5 # ffff0005 <__AHB_SRAM_segment_end__+0xfde8005>
80004998:	3b4d                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_axis, 0);
8000499a:	4581                	li	a1,0
8000499c:	010107b7          	lui	a5,0x1010
800049a0:	00678513          	addi	a0,a5,6 # 1010006 <_flash_size+0x10006>
800049a4:	335d                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_axic, 0);
800049a6:	4581                	li	a1,0
800049a8:	010207b7          	lui	a5,0x1020
800049ac:	00778513          	addi	a0,a5,7 # 1020007 <_flash_size+0x20007>
800049b0:	3b69                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_axin, 0);
800049b2:	4581                	li	a1,0
800049b4:	010307b7          	lui	a5,0x1030
800049b8:	00878513          	addi	a0,a5,8 # 1030008 <_flash_size+0x30008>
800049bc:	3379                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_rom0, 0);
800049be:	4581                	li	a1,0
800049c0:	010407b7          	lui	a5,0x1040
800049c4:	60678513          	addi	a0,a5,1542 # 1040606 <_flash_size+0x40606>
800049c8:	3349                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_xpi0, 0);
800049ca:	4581                	li	a1,0
800049cc:	016f07b7          	lui	a5,0x16f0
800049d0:	03f78513          	addi	a0,a5,63 # 16f003f <__SHARE_RAM_segment_end__+0x3f003f>
800049d4:	3b9d                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_lmm0, 0);
800049d6:	4581                	li	a1,0
800049d8:	010517b7          	lui	a5,0x1051
800049dc:	b0078513          	addi	a0,a5,-1280 # 1050b00 <_flash_size+0x50b00>
800049e0:	33ad                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_lmm1, 0);
800049e2:	4581                	li	a1,0
800049e4:	010517b7          	lui	a5,0x1051
800049e8:	c0078513          	addi	a0,a5,-1024 # 1050c00 <_flash_size+0x50c00>
800049ec:	3bb9                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_ram0, 0);
800049ee:	4581                	li	a1,0
800049f0:	017107b7          	lui	a5,0x1710
800049f4:	50078513          	addi	a0,a5,1280 # 1710500 <__SHARE_RAM_segment_end__+0x410500>
800049f8:	3b89                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_ram1, 0);
800049fa:	4581                	li	a1,0
800049fc:	017207b7          	lui	a5,0x1720
80004a00:	50178513          	addi	a0,a5,1281 # 1720501 <__SHARE_RAM_segment_end__+0x420501>
80004a04:	3399                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_hdma, 0);
80004a06:	4581                	li	a1,0
80004a08:	013b07b7          	lui	a5,0x13b0
80004a0c:	40078513          	addi	a0,a5,1024 # 13b0400 <__SHARE_RAM_segment_end__+0xb0400>
80004a10:	3b2d                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_xdma, 0);
80004a12:	4581                	li	a1,0
80004a14:	017307b7          	lui	a5,0x1730
80004a18:	60478513          	addi	a0,a5,1540 # 1730604 <__SHARE_RAM_segment_end__+0x430604>
80004a1c:	333d                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_gpio, 0);
80004a1e:	4581                	li	a1,0
80004a20:	013907b7          	lui	a5,0x1390
80004a24:	40078513          	addi	a0,a5,1024 # 1390400 <__SHARE_RAM_segment_end__+0x90400>
80004a28:	330d                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_ptpc, 0);
80004a2a:	4581                	li	a1,0
80004a2c:	015107b7          	lui	a5,0x1510
80004a30:	40078513          	addi	a0,a5,1024 # 1510400 <__SHARE_RAM_segment_end__+0x210400>
80004a34:	3b19                	jal	8000474a <clock_add_to_group>
    /* Motor Related */
    clock_add_to_group(clock_qei0, 0);
80004a36:	4581                	li	a1,0
80004a38:	015207b7          	lui	a5,0x1520
80004a3c:	40078513          	addi	a0,a5,1024 # 1520400 <__SHARE_RAM_segment_end__+0x220400>
80004a40:	3329                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_qei1, 0);
80004a42:	4581                	li	a1,0
80004a44:	015307b7          	lui	a5,0x1530
80004a48:	40078513          	addi	a0,a5,1024 # 1530400 <__SHARE_RAM_segment_end__+0x230400>
80004a4c:	39fd                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_qei2, 0);
80004a4e:	4581                	li	a1,0
80004a50:	015407b7          	lui	a5,0x1540
80004a54:	40078513          	addi	a0,a5,1024 # 1540400 <__SHARE_RAM_segment_end__+0x240400>
80004a58:	39cd                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_qei3, 0);
80004a5a:	4581                	li	a1,0
80004a5c:	015507b7          	lui	a5,0x1550
80004a60:	40078513          	addi	a0,a5,1024 # 1550400 <__SHARE_RAM_segment_end__+0x250400>
80004a64:	31dd                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_qeo0, 0);
80004a66:	4581                	li	a1,0
80004a68:	015607b7          	lui	a5,0x1560
80004a6c:	40078513          	addi	a0,a5,1024 # 1560400 <__SHARE_RAM_segment_end__+0x260400>
80004a70:	39e9                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_qeo1, 0);
80004a72:	4581                	li	a1,0
80004a74:	015707b7          	lui	a5,0x1570
80004a78:	40078513          	addi	a0,a5,1024 # 1570400 <__SHARE_RAM_segment_end__+0x270400>
80004a7c:	31f9                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_qeo2, 0);
80004a7e:	4581                	li	a1,0
80004a80:	015807b7          	lui	a5,0x1580
80004a84:	40078513          	addi	a0,a5,1024 # 1580400 <__SHARE_RAM_segment_end__+0x280400>
80004a88:	31c9                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_qeo3, 0);
80004a8a:	4581                	li	a1,0
80004a8c:	015907b7          	lui	a5,0x1590
80004a90:	40078513          	addi	a0,a5,1024 # 1590400 <__SHARE_RAM_segment_end__+0x290400>
80004a94:	395d                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_pwm0, 0);
80004a96:	4581                	li	a1,0
80004a98:	015a07b7          	lui	a5,0x15a0
80004a9c:	40078513          	addi	a0,a5,1024 # 15a0400 <__SHARE_RAM_segment_end__+0x2a0400>
80004aa0:	316d                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_pwm1, 0);
80004aa2:	4581                	li	a1,0
80004aa4:	015b07b7          	lui	a5,0x15b0
80004aa8:	40078513          	addi	a0,a5,1024 # 15b0400 <__SHARE_RAM_segment_end__+0x2b0400>
80004aac:	3979                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_pwm2, 0);
80004aae:	4581                	li	a1,0
80004ab0:	015c07b7          	lui	a5,0x15c0
80004ab4:	40078513          	addi	a0,a5,1024 # 15c0400 <__SHARE_RAM_segment_end__+0x2c0400>
80004ab8:	3949                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_pwm3, 0);
80004aba:	4581                	li	a1,0
80004abc:	015d07b7          	lui	a5,0x15d0
80004ac0:	40078513          	addi	a0,a5,1024 # 15d0400 <__SHARE_RAM_segment_end__+0x2d0400>
80004ac4:	3159                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_rdc0, 0);
80004ac6:	4581                	li	a1,0
80004ac8:	015e07b7          	lui	a5,0x15e0
80004acc:	40078513          	addi	a0,a5,1024 # 15e0400 <__SHARE_RAM_segment_end__+0x2e0400>
80004ad0:	39ad                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_rdc1, 0);
80004ad2:	4581                	li	a1,0
80004ad4:	015f07b7          	lui	a5,0x15f0
80004ad8:	40078513          	addi	a0,a5,1024 # 15f0400 <__SHARE_RAM_segment_end__+0x2f0400>
80004adc:	31bd                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_plb0, 0);
80004ade:	4581                	li	a1,0
80004ae0:	016207b7          	lui	a5,0x1620
80004ae4:	40078513          	addi	a0,a5,1024 # 1620400 <__SHARE_RAM_segment_end__+0x320400>
80004ae8:	318d                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_sei0, 0);
80004aea:	4581                	li	a1,0
80004aec:	016307b7          	lui	a5,0x1630
80004af0:	40078513          	addi	a0,a5,1024 # 1630400 <__SHARE_RAM_segment_end__+0x330400>
80004af4:	3999                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_mtg0, 0);
80004af6:	4581                	li	a1,0
80004af8:	016407b7          	lui	a5,0x1640
80004afc:	40078513          	addi	a0,a5,1024 # 1640400 <__SHARE_RAM_segment_end__+0x340400>
80004b00:	31a9                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_mtg1, 0);
80004b02:	4581                	li	a1,0
80004b04:	016507b7          	lui	a5,0x1650
80004b08:	40078513          	addi	a0,a5,1024 # 1650400 <__SHARE_RAM_segment_end__+0x350400>
80004b0c:	393d                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_vsc0, 0);
80004b0e:	4581                	li	a1,0
80004b10:	016607b7          	lui	a5,0x1660
80004b14:	40078513          	addi	a0,a5,1024 # 1660400 <__SHARE_RAM_segment_end__+0x360400>
80004b18:	390d                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_vsc1, 0);
80004b1a:	4581                	li	a1,0
80004b1c:	016707b7          	lui	a5,0x1670
80004b20:	40078513          	addi	a0,a5,1024 # 1670400 <__SHARE_RAM_segment_end__+0x370400>
80004b24:	311d                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_clc0, 0);
80004b26:	4581                	li	a1,0
80004b28:	016807b7          	lui	a5,0x1680
80004b2c:	40078513          	addi	a0,a5,1024 # 1680400 <__SHARE_RAM_segment_end__+0x380400>
80004b30:	3929                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_clc1, 0);
80004b32:	4581                	li	a1,0
80004b34:	016907b7          	lui	a5,0x1690
80004b38:	40078513          	addi	a0,a5,1024 # 1690400 <__SHARE_RAM_segment_end__+0x390400>
80004b3c:	3139                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_emds, 0);
80004b3e:	4581                	li	a1,0
80004b40:	016a07b7          	lui	a5,0x16a0
80004b44:	40078513          	addi	a0,a5,1024 # 16a0400 <__SHARE_RAM_segment_end__+0x3a0400>
80004b48:	3109                	jal	8000474a <clock_add_to_group>
    /* Connect Group0 to CPU0 */
    clock_connect_group_to_cpu(0, 0);
80004b4a:	4581                	li	a1,0
80004b4c:	4501                	li	a0,0
80004b4e:	27f020ef          	jal	800075cc <clock_connect_group_to_cpu>

    /* Add the CPU1 clock to Group1 */
    clock_add_to_group(clock_cpu1, 1);
80004b52:	4585                	li	a1,1
80004b54:	000807b7          	lui	a5,0x80
80004b58:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80004b5c:	36fd                	jal	8000474a <clock_add_to_group>
    clock_add_to_group(clock_mchtmr1, 1);
80004b5e:	4585                	li	a1,1
80004b60:	010807b7          	lui	a5,0x1080
80004b64:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
80004b68:	36cd                	jal	8000474a <clock_add_to_group>
    /* Connect Group1 to CPU1 */
    clock_connect_group_to_cpu(1, 1);
80004b6a:	4585                	li	a1,1
80004b6c:	4505                	li	a0,1
80004b6e:	25f020ef          	jal	800075cc <clock_connect_group_to_cpu>

    /* Bump up DCDC voltage to 1275mv */
    pcfg_dcdc_set_voltage(HPM_PCFG, 1275);
80004b72:	4fb00593          	li	a1,1275
80004b76:	f4104537          	lui	a0,0xf4104
80004b7a:	220040ef          	jal	80008d9a <pcfg_dcdc_set_voltage>
    pcfg_dcdc_switch_to_dcm_mode(HPM_PCFG);
80004b7e:	f4104537          	lui	a0,0xf4104
80004b82:	1c9000ef          	jal	8000554a <pcfg_dcdc_switch_to_dcm_mode>

    /* Set CPU clock to 600MHz */
    clock_set_source_divider(clock_cpu0, clk_src_pll0_clk0, 1);
80004b86:	4605                	li	a2,1
80004b88:	4585                	li	a1,1
80004b8a:	4501                	li	a0,0
80004b8c:	15d020ef          	jal	800074e8 <clock_set_source_divider>
    clock_set_source_divider(clock_cpu1, clk_src_pll0_clk0, 1);
80004b90:	4605                	li	a2,1
80004b92:	4585                	li	a1,1
80004b94:	000807b7          	lui	a5,0x80
80004b98:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80004b9c:	14d020ef          	jal	800074e8 <clock_set_source_divider>

    /* Configure mchtmr to 24MHz */
    clock_set_source_divider(clock_mchtmr0, clk_src_osc24m, 1);
80004ba0:	4605                	li	a2,1
80004ba2:	4581                	li	a1,0
80004ba4:	010607b7          	lui	a5,0x1060
80004ba8:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
80004bac:	13d020ef          	jal	800074e8 <clock_set_source_divider>
    clock_set_source_divider(clock_mchtmr1, clk_src_osc24m, 1);
80004bb0:	4605                	li	a2,1
80004bb2:	4581                	li	a1,0
80004bb4:	010807b7          	lui	a5,0x1080
80004bb8:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
80004bbc:	12d020ef          	jal	800074e8 <clock_set_source_divider>

    clock_update_core_clock();
80004bc0:	3999                	jal	80004816 <clock_update_core_clock>
}
80004bc2:	0001                	nop
80004bc4:	40f2                	lw	ra,28(sp)
80004bc6:	6105                	addi	sp,sp,32
80004bc8:	8082                	ret

Disassembly of section .text.board_init_adc_clock:

80004bca <board_init_adc_clock>:
{
    init_adc16_pins();
}

uint32_t board_init_adc_clock(void *ptr, bool clk_src_bus)  /* motor system should be use clk_adc_src_ahb0 */
{
80004bca:	7179                	addi	sp,sp,-48
80004bcc:	d606                	sw	ra,44(sp)
80004bce:	c62a                	sw	a0,12(sp)
80004bd0:	87ae                	mv	a5,a1
80004bd2:	00f105a3          	sb	a5,11(sp)
    uint32_t freq = 0;
80004bd6:	ce02                	sw	zero,28(sp)

    if (ptr == (void *)HPM_ADC0) {
80004bd8:	4732                	lw	a4,12(sp)
80004bda:	f01007b7          	lui	a5,0xf0100
80004bde:	04f71763          	bne	a4,a5,80004c2c <.L159>
        clock_add_to_group(clock_adc0, 0);
80004be2:	4581                	li	a1,0
80004be4:	013d07b7          	lui	a5,0x13d0
80004be8:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004bec:	3eb9                	jal	8000474a <clock_add_to_group>
        if (clk_src_bus) {
80004bee:	00b14783          	lbu	a5,11(sp)
80004bf2:	cb81                	beqz	a5,80004c02 <.L160>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc0, clk_adc_src_ahb0);
80004bf4:	45c5                	li	a1,17
80004bf6:	013d07b7          	lui	a5,0x13d0
80004bfa:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004bfe:	3c7d                	jal	800046bc <clock_set_adc_source>
80004c00:	a831                	j	80004c1c <.L161>

80004c02 <.L160>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc0, clk_adc_src_ana0);
80004c02:	45c1                	li	a1,16
80004c04:	013d07b7          	lui	a5,0x13d0
80004c08:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004c0c:	3c45                	jal	800046bc <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004c0e:	4611                	li	a2,4
80004c10:	458d                	li	a1,3
80004c12:	77c1                	lui	a5,0xffff0
80004c14:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004c18:	0d1020ef          	jal	800074e8 <clock_set_source_divider>

80004c1c <.L161>:
        }
        freq = clock_get_frequency(clock_adc0);
80004c1c:	013d07b7          	lui	a5,0x13d0
80004c20:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004c24:	706020ef          	jal	8000732a <clock_get_frequency>
80004c28:	ce2a                	sw	a0,28(sp)
80004c2a:	a8f5                	j	80004d26 <.L162>

80004c2c <.L159>:
    } else if (ptr == (void *)HPM_ADC1) {
80004c2c:	4732                	lw	a4,12(sp)
80004c2e:	f01047b7          	lui	a5,0xf0104
80004c32:	04f71763          	bne	a4,a5,80004c80 <.L163>
        clock_add_to_group(clock_adc1, 0);
80004c36:	4581                	li	a1,0
80004c38:	013e07b7          	lui	a5,0x13e0
80004c3c:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004c40:	3629                	jal	8000474a <clock_add_to_group>
        if (clk_src_bus) {
80004c42:	00b14783          	lbu	a5,11(sp)
80004c46:	cb81                	beqz	a5,80004c56 <.L164>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc1, clk_adc_src_ahb0);
80004c48:	45c5                	li	a1,17
80004c4a:	013e07b7          	lui	a5,0x13e0
80004c4e:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004c52:	34ad                	jal	800046bc <clock_set_adc_source>
80004c54:	a831                	j	80004c70 <.L165>

80004c56 <.L164>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc1, clk_adc_src_ana1);
80004c56:	45c1                	li	a1,16
80004c58:	013e07b7          	lui	a5,0x13e0
80004c5c:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004c60:	3cb1                	jal	800046bc <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004c62:	4611                	li	a2,4
80004c64:	458d                	li	a1,3
80004c66:	77c1                	lui	a5,0xffff0
80004c68:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004c6c:	07d020ef          	jal	800074e8 <clock_set_source_divider>

80004c70 <.L165>:
        }
        freq = clock_get_frequency(clock_adc1);
80004c70:	013e07b7          	lui	a5,0x13e0
80004c74:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004c78:	6b2020ef          	jal	8000732a <clock_get_frequency>
80004c7c:	ce2a                	sw	a0,28(sp)
80004c7e:	a065                	j	80004d26 <.L162>

80004c80 <.L163>:
    } else if (ptr == (void *)HPM_ADC2) {
80004c80:	4732                	lw	a4,12(sp)
80004c82:	f01087b7          	lui	a5,0xf0108
80004c86:	04f71763          	bne	a4,a5,80004cd4 <.L166>
        clock_add_to_group(clock_adc2, 0);
80004c8a:	4581                	li	a1,0
80004c8c:	013f07b7          	lui	a5,0x13f0
80004c90:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004c94:	3c5d                	jal	8000474a <clock_add_to_group>
        if (clk_src_bus) {
80004c96:	00b14783          	lbu	a5,11(sp)
80004c9a:	cb81                	beqz	a5,80004caa <.L167>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc2, clk_adc_src_ahb0);
80004c9c:	45c5                	li	a1,17
80004c9e:	013f07b7          	lui	a5,0x13f0
80004ca2:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004ca6:	3c19                	jal	800046bc <clock_set_adc_source>
80004ca8:	a831                	j	80004cc4 <.L168>

80004caa <.L167>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc2, clk_adc_src_ana2);
80004caa:	45c1                	li	a1,16
80004cac:	013f07b7          	lui	a5,0x13f0
80004cb0:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004cb4:	3421                	jal	800046bc <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004cb6:	4611                	li	a2,4
80004cb8:	458d                	li	a1,3
80004cba:	77c1                	lui	a5,0xffff0
80004cbc:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004cc0:	029020ef          	jal	800074e8 <clock_set_source_divider>

80004cc4 <.L168>:
        }
        freq = clock_get_frequency(clock_adc2);
80004cc4:	013f07b7          	lui	a5,0x13f0
80004cc8:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004ccc:	65e020ef          	jal	8000732a <clock_get_frequency>
80004cd0:	ce2a                	sw	a0,28(sp)
80004cd2:	a891                	j	80004d26 <.L162>

80004cd4 <.L166>:
    } else if (ptr == (void *)HPM_ADC3) {
80004cd4:	4732                	lw	a4,12(sp)
80004cd6:	f010c7b7          	lui	a5,0xf010c
80004cda:	04f71663          	bne	a4,a5,80004d26 <.L162>
        clock_add_to_group(clock_adc3, 0);
80004cde:	4581                	li	a1,0
80004ce0:	014007b7          	lui	a5,0x1400
80004ce4:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004ce8:	348d                	jal	8000474a <clock_add_to_group>
        if (clk_src_bus) {
80004cea:	00b14783          	lbu	a5,11(sp)
80004cee:	cb81                	beqz	a5,80004cfe <.L169>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc3, clk_adc_src_ahb0);
80004cf0:	45c5                	li	a1,17
80004cf2:	014007b7          	lui	a5,0x1400
80004cf6:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004cfa:	32c9                	jal	800046bc <clock_set_adc_source>
80004cfc:	a831                	j	80004d18 <.L170>

80004cfe <.L169>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc3, clk_adc_src_ana3);
80004cfe:	45c1                	li	a1,16
80004d00:	014007b7          	lui	a5,0x1400
80004d04:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004d08:	3a55                	jal	800046bc <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004d0a:	4611                	li	a2,4
80004d0c:	458d                	li	a1,3
80004d0e:	77c1                	lui	a5,0xffff0
80004d10:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004d14:	7d4020ef          	jal	800074e8 <clock_set_source_divider>

80004d18 <.L170>:
        }
        freq = clock_get_frequency(clock_adc3);
80004d18:	014007b7          	lui	a5,0x1400
80004d1c:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004d20:	60a020ef          	jal	8000732a <clock_get_frequency>
80004d24:	ce2a                	sw	a0,28(sp)

80004d26 <.L162>:
    } else {
        ;
    }

    return freq;
80004d26:	47f2                	lw	a5,28(sp)
}
80004d28:	853e                	mv	a0,a5
80004d2a:	50b2                	lw	ra,44(sp)
80004d2c:	6145                	addi	sp,sp,48
80004d2e:	8082                	ret

Disassembly of section .text.uart_init:

80004d30 <uart_init>:
    }
    return false;
}

hpm_stat_t uart_init(UART_Type *ptr, uart_config_t *config)
{
80004d30:	7179                	addi	sp,sp,-48
80004d32:	d606                	sw	ra,44(sp)
80004d34:	c62a                	sw	a0,12(sp)
80004d36:	c42e                	sw	a1,8(sp)
    uint32_t tmp;
    uint8_t osc;
    uint16_t div;

    /* disable all interrupts */
    ptr->IER = 0;
80004d38:	47b2                	lw	a5,12(sp)
80004d3a:	0207a223          	sw	zero,36(a5)
    /* Set DLAB to 1 */
    ptr->LCR |= UART_LCR_DLAB_MASK;
80004d3e:	47b2                	lw	a5,12(sp)
80004d40:	57dc                	lw	a5,44(a5)
80004d42:	0807e713          	ori	a4,a5,128
80004d46:	47b2                	lw	a5,12(sp)
80004d48:	d7d8                	sw	a4,44(a5)

    if (!uart_calculate_baudrate(config->src_freq_in_hz, config->baudrate, &div, &osc)) {
80004d4a:	47a2                	lw	a5,8(sp)
80004d4c:	4398                	lw	a4,0(a5)
80004d4e:	47a2                	lw	a5,8(sp)
80004d50:	43dc                	lw	a5,4(a5)
80004d52:	01b10693          	addi	a3,sp,27
80004d56:	0830                	addi	a2,sp,24
80004d58:	85be                	mv	a1,a5
80004d5a:	853a                	mv	a0,a4
80004d5c:	7e7020ef          	jal	80007d42 <uart_calculate_baudrate>
80004d60:	87aa                	mv	a5,a0
80004d62:	0017c793          	xori	a5,a5,1
80004d66:	0ff7f793          	zext.b	a5,a5
80004d6a:	c781                	beqz	a5,80004d72 <.L27>
        return status_uart_no_suitable_baudrate_parameter_found;
80004d6c:	3e900793          	li	a5,1001
80004d70:	a251                	j	80004ef4 <.L44>

80004d72 <.L27>:
    }
    ptr->OSCR = (ptr->OSCR & ~UART_OSCR_OSC_MASK)
80004d72:	47b2                	lw	a5,12(sp)
80004d74:	4bdc                	lw	a5,20(a5)
80004d76:	fe07f713          	andi	a4,a5,-32
        | UART_OSCR_OSC_SET(osc);
80004d7a:	01b14783          	lbu	a5,27(sp)
80004d7e:	8bfd                	andi	a5,a5,31
80004d80:	8f5d                	or	a4,a4,a5
    ptr->OSCR = (ptr->OSCR & ~UART_OSCR_OSC_MASK)
80004d82:	47b2                	lw	a5,12(sp)
80004d84:	cbd8                	sw	a4,20(a5)
    ptr->DLL = UART_DLL_DLL_SET(div >> 0);
80004d86:	01815783          	lhu	a5,24(sp)
80004d8a:	0ff7f713          	zext.b	a4,a5
80004d8e:	47b2                	lw	a5,12(sp)
80004d90:	d398                	sw	a4,32(a5)
    ptr->DLM = UART_DLM_DLM_SET(div >> 8);
80004d92:	01815783          	lhu	a5,24(sp)
80004d96:	83a1                	srli	a5,a5,0x8
80004d98:	0807c7b3          	zext.h	a5,a5
80004d9c:	0ff7f713          	zext.b	a4,a5
80004da0:	47b2                	lw	a5,12(sp)
80004da2:	d3d8                	sw	a4,36(a5)

    /* DLAB bit needs to be cleared once baudrate is configured */
    tmp = ptr->LCR & (~UART_LCR_DLAB_MASK);
80004da4:	47b2                	lw	a5,12(sp)
80004da6:	57dc                	lw	a5,44(a5)
80004da8:	f7f7f793          	andi	a5,a5,-129
80004dac:	ce3e                	sw	a5,28(sp)

    tmp &= ~(UART_LCR_SPS_MASK | UART_LCR_EPS_MASK | UART_LCR_PEN_MASK);
80004dae:	47f2                	lw	a5,28(sp)
80004db0:	fc77f793          	andi	a5,a5,-57
80004db4:	ce3e                	sw	a5,28(sp)
    switch (config->parity) {
80004db6:	47a2                	lw	a5,8(sp)
80004db8:	00a7c783          	lbu	a5,10(a5)
80004dbc:	4711                	li	a4,4
80004dbe:	02f76d63          	bltu	a4,a5,80004df8 <.L29>
80004dc2:	00279713          	slli	a4,a5,0x2
80004dc6:	9cc18793          	addi	a5,gp,-1588 # 80003264 <.L31>
80004dca:	97ba                	add	a5,a5,a4
80004dcc:	439c                	lw	a5,0(a5)
80004dce:	8782                	jr	a5

80004dd0 <.L34>:
    case parity_none:
        break;
    case parity_odd:
        tmp |= UART_LCR_PEN_MASK;
80004dd0:	47f2                	lw	a5,28(sp)
80004dd2:	0087e793          	ori	a5,a5,8
80004dd6:	ce3e                	sw	a5,28(sp)
        break;
80004dd8:	a01d                	j	80004dfe <.L36>

80004dda <.L33>:
    case parity_even:
        tmp |= UART_LCR_PEN_MASK | UART_LCR_EPS_MASK;
80004dda:	47f2                	lw	a5,28(sp)
80004ddc:	0187e793          	ori	a5,a5,24
80004de0:	ce3e                	sw	a5,28(sp)
        break;
80004de2:	a831                	j	80004dfe <.L36>

80004de4 <.L32>:
    case parity_always_1:
        tmp |= UART_LCR_PEN_MASK | UART_LCR_SPS_MASK;
80004de4:	47f2                	lw	a5,28(sp)
80004de6:	0287e793          	ori	a5,a5,40
80004dea:	ce3e                	sw	a5,28(sp)
        break;
80004dec:	a809                	j	80004dfe <.L36>

80004dee <.L30>:
    case parity_always_0:
        tmp |= UART_LCR_EPS_MASK | UART_LCR_PEN_MASK
80004dee:	47f2                	lw	a5,28(sp)
80004df0:	0387e793          	ori	a5,a5,56
80004df4:	ce3e                	sw	a5,28(sp)
            | UART_LCR_SPS_MASK;
        break;
80004df6:	a021                	j	80004dfe <.L36>

80004df8 <.L29>:
    default:
        /* invalid configuration */
        return status_invalid_argument;
80004df8:	4789                	li	a5,2
80004dfa:	a8ed                	j	80004ef4 <.L44>

80004dfc <.L45>:
        break;
80004dfc:	0001                	nop

80004dfe <.L36>:
    }

    tmp &= ~(UART_LCR_STB_MASK | UART_LCR_WLS_MASK);
80004dfe:	47f2                	lw	a5,28(sp)
80004e00:	9be1                	andi	a5,a5,-8
80004e02:	ce3e                	sw	a5,28(sp)
    switch (config->num_of_stop_bits) {
80004e04:	47a2                	lw	a5,8(sp)
80004e06:	0087c783          	lbu	a5,8(a5)
80004e0a:	4709                	li	a4,2
80004e0c:	00e78e63          	beq	a5,a4,80004e28 <.L37>
80004e10:	4709                	li	a4,2
80004e12:	02f74663          	blt	a4,a5,80004e3e <.L38>
80004e16:	c795                	beqz	a5,80004e42 <.L46>
80004e18:	4705                	li	a4,1
80004e1a:	02e79263          	bne	a5,a4,80004e3e <.L38>
    case stop_bits_1:
        break;
    case stop_bits_1_5:
        tmp |= UART_LCR_STB_MASK;
80004e1e:	47f2                	lw	a5,28(sp)
80004e20:	0047e793          	ori	a5,a5,4
80004e24:	ce3e                	sw	a5,28(sp)
        break;
80004e26:	a839                	j	80004e44 <.L41>

80004e28 <.L37>:
    case stop_bits_2:
        if (config->word_length < word_length_6_bits) {
80004e28:	47a2                	lw	a5,8(sp)
80004e2a:	0097c783          	lbu	a5,9(a5)
80004e2e:	e399                	bnez	a5,80004e34 <.L42>
            /* invalid configuration */
            return status_invalid_argument;
80004e30:	4789                	li	a5,2
80004e32:	a0c9                	j	80004ef4 <.L44>

80004e34 <.L42>:
        }
        tmp |= UART_LCR_STB_MASK;
80004e34:	47f2                	lw	a5,28(sp)
80004e36:	0047e793          	ori	a5,a5,4
80004e3a:	ce3e                	sw	a5,28(sp)
        break;
80004e3c:	a021                	j	80004e44 <.L41>

80004e3e <.L38>:
    default:
        /* invalid configuration */
        return status_invalid_argument;
80004e3e:	4789                	li	a5,2
80004e40:	a855                	j	80004ef4 <.L44>

80004e42 <.L46>:
        break;
80004e42:	0001                	nop

80004e44 <.L41>:
    }

    ptr->LCR = tmp | UART_LCR_WLS_SET(config->word_length);
80004e44:	47a2                	lw	a5,8(sp)
80004e46:	0097c783          	lbu	a5,9(a5)
80004e4a:	0037f713          	andi	a4,a5,3
80004e4e:	47f2                	lw	a5,28(sp)
80004e50:	8f5d                	or	a4,a4,a5
80004e52:	47b2                	lw	a5,12(sp)
80004e54:	d7d8                	sw	a4,44(a5)

#if defined(HPM_IP_FEATURE_UART_FINE_FIFO_THRLD) && (HPM_IP_FEATURE_UART_FINE_FIFO_THRLD == 1)
    /* reset TX and RX fifo */
    ptr->FCRR = UART_FCRR_TFIFORST_MASK | UART_FCRR_RFIFORST_MASK;
80004e56:	47b2                	lw	a5,12(sp)
80004e58:	4719                	li	a4,6
80004e5a:	cf98                	sw	a4,24(a5)
    /* Enable FIFO */
    ptr->FCRR = UART_FCRR_FIFOT4EN_MASK
        | UART_FCRR_FIFOE_SET(config->fifo_enable)
80004e5c:	47a2                	lw	a5,8(sp)
80004e5e:	00e7c783          	lbu	a5,14(a5)
80004e62:	86be                	mv	a3,a5
        | UART_FCRR_TFIFOT4_SET(config->tx_fifo_level)
80004e64:	47a2                	lw	a5,8(sp)
80004e66:	00b7c783          	lbu	a5,11(a5)
80004e6a:	01079713          	slli	a4,a5,0x10
80004e6e:	001f07b7          	lui	a5,0x1f0
80004e72:	8ff9                	and	a5,a5,a4
80004e74:	00f6e733          	or	a4,a3,a5
        | UART_FCRR_RFIFOT4_SET(config->rx_fifo_level)
80004e78:	47a2                	lw	a5,8(sp)
80004e7a:	00c7c783          	lbu	a5,12(a5) # 1f000c <__AXI_SRAM_segment_size__+0x17000c>
80004e7e:	00879693          	slli	a3,a5,0x8
80004e82:	6789                	lui	a5,0x2
80004e84:	f0078793          	addi	a5,a5,-256 # 1f00 <__NOR_CFG_OPTION_segment_size__+0x1300>
80004e88:	8ff5                	and	a5,a5,a3
80004e8a:	8f5d                	or	a4,a4,a5
#if defined(HPM_IP_FEATURE_UART_DISABLE_DMA_TIMEOUT) && (HPM_IP_FEATURE_UART_DISABLE_DMA_TIMEOUT == 1)
        | UART_FCRR_TMOUT_RXDMA_DIS_MASK /**< disable RX timeout trigger dma */
#endif
        | UART_FCRR_DMAE_SET(config->dma_enable);
80004e8c:	47a2                	lw	a5,8(sp)
80004e8e:	00d7c783          	lbu	a5,13(a5)
80004e92:	078e                	slli	a5,a5,0x3
80004e94:	8ba1                	andi	a5,a5,8
80004e96:	8f5d                	or	a4,a4,a5
80004e98:	008007b7          	lui	a5,0x800
80004e9c:	8f5d                	or	a4,a4,a5
    ptr->FCRR = UART_FCRR_FIFOT4EN_MASK
80004e9e:	47b2                	lw	a5,12(sp)
80004ea0:	cf98                	sw	a4,24(a5)
    ptr->FCR = tmp;
    /* store FCR register value */
    ptr->GPR = tmp;
#endif

    uart_modem_config(ptr, &config->modem_config);
80004ea2:	47a2                	lw	a5,8(sp)
80004ea4:	07bd                	addi	a5,a5,15 # 80000f <__DLM_segment_end__+0x5c000f>
80004ea6:	85be                	mv	a1,a5
80004ea8:	4532                	lw	a0,12(sp)
80004eaa:	595020ef          	jal	80007c3e <uart_modem_config>

#if defined(HPM_IP_FEATURE_UART_RX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_RX_IDLE_DETECT == 1)
    uart_init_rxline_idle_detection(ptr, config->rxidle_config);
80004eae:	47a2                	lw	a5,8(sp)
80004eb0:	0127d703          	lhu	a4,18(a5)
80004eb4:	0147d783          	lhu	a5,20(a5)
80004eb8:	07c2                	slli	a5,a5,0x10
80004eba:	8fd9                	or	a5,a5,a4
80004ebc:	873e                	mv	a4,a5
80004ebe:	85ba                	mv	a1,a4
80004ec0:	4532                	lw	a0,12(sp)
80004ec2:	124030ef          	jal	80007fe6 <uart_init_rxline_idle_detection>
#endif

#if defined(HPM_IP_FEATURE_UART_TX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_TX_IDLE_DETECT == 1)
    uart_init_txline_idle_detection(ptr, config->txidle_config);
80004ec6:	47a2                	lw	a5,8(sp)
80004ec8:	0167d703          	lhu	a4,22(a5)
80004ecc:	0187d783          	lhu	a5,24(a5)
80004ed0:	07c2                	slli	a5,a5,0x10
80004ed2:	8fd9                	or	a5,a5,a4
80004ed4:	873e                	mv	a4,a5
80004ed6:	85ba                	mv	a1,a4
80004ed8:	4532                	lw	a0,12(sp)
80004eda:	2885                	jal	80004f4a <uart_init_txline_idle_detection>
#endif

#if defined(HPM_IP_FEATURE_UART_RX_EN) && (HPM_IP_FEATURE_UART_RX_EN == 1)
    if (config->rx_enable) {
80004edc:	47a2                	lw	a5,8(sp)
80004ede:	01a7c783          	lbu	a5,26(a5)
80004ee2:	cb81                	beqz	a5,80004ef2 <.L43>
        ptr->IDLE_CFG |= UART_IDLE_CFG_RXEN_MASK;
80004ee4:	47b2                	lw	a5,12(sp)
80004ee6:	43d8                	lw	a4,4(a5)
80004ee8:	28b01793          	bseti	a5,zero,0xb
80004eec:	8f5d                	or	a4,a4,a5
80004eee:	47b2                	lw	a5,12(sp)
80004ef0:	c3d8                	sw	a4,4(a5)

80004ef2 <.L43>:
    }
#endif
    return status_success;
80004ef2:	4781                	li	a5,0

80004ef4 <.L44>:
}
80004ef4:	853e                	mv	a0,a5
80004ef6:	50b2                	lw	ra,44(sp)
80004ef8:	6145                	addi	sp,sp,48
80004efa:	8082                	ret

Disassembly of section .text.uart_send_byte:

80004efc <uart_send_byte>:

    return status_success;
}

hpm_stat_t uart_send_byte(UART_Type *ptr, uint8_t c)
{
80004efc:	1101                	addi	sp,sp,-32
80004efe:	c62a                	sw	a0,12(sp)
80004f00:	87ae                	mv	a5,a1
80004f02:	00f105a3          	sb	a5,11(sp)
    uint32_t retry = 0;
80004f06:	ce02                	sw	zero,28(sp)

    while (!(ptr->LSR & UART_LSR_THRE_MASK)) {
80004f08:	a811                	j	80004f1c <.L52>

80004f0a <.L55>:
        if (retry > HPM_UART_DRV_RETRY_COUNT) {
80004f0a:	4772                	lw	a4,28(sp)
80004f0c:	6785                	lui	a5,0x1
80004f0e:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80004f12:	00e7eb63          	bltu	a5,a4,80004f28 <.L58>
            break;
        }
        retry++;
80004f16:	47f2                	lw	a5,28(sp)
80004f18:	0785                	addi	a5,a5,1
80004f1a:	ce3e                	sw	a5,28(sp)

80004f1c <.L52>:
    while (!(ptr->LSR & UART_LSR_THRE_MASK)) {
80004f1c:	47b2                	lw	a5,12(sp)
80004f1e:	5bdc                	lw	a5,52(a5)
80004f20:	0207f793          	andi	a5,a5,32
80004f24:	d3fd                	beqz	a5,80004f0a <.L55>
80004f26:	a011                	j	80004f2a <.L54>

80004f28 <.L58>:
            break;
80004f28:	0001                	nop

80004f2a <.L54>:
    }

    if (retry > HPM_UART_DRV_RETRY_COUNT) {
80004f2a:	4772                	lw	a4,28(sp)
80004f2c:	6785                	lui	a5,0x1
80004f2e:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80004f32:	00e7f463          	bgeu	a5,a4,80004f3a <.L56>
        return status_timeout;
80004f36:	478d                	li	a5,3
80004f38:	a031                	j	80004f44 <.L57>

80004f3a <.L56>:
    }

    ptr->THR = UART_THR_THR_SET(c);
80004f3a:	00b14703          	lbu	a4,11(sp)
80004f3e:	47b2                	lw	a5,12(sp)
80004f40:	d398                	sw	a4,32(a5)
    return status_success;
80004f42:	4781                	li	a5,0

80004f44 <.L57>:
}
80004f44:	853e                	mv	a0,a5
80004f46:	6105                	addi	sp,sp,32
80004f48:	8082                	ret

Disassembly of section .text.uart_init_txline_idle_detection:

80004f4a <uart_init_txline_idle_detection>:
}
#endif

#if defined(HPM_IP_FEATURE_UART_TX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_TX_IDLE_DETECT == 1)
hpm_stat_t uart_init_txline_idle_detection(UART_Type *ptr, uart_rxline_idle_config_t txidle_config)
{
80004f4a:	1101                	addi	sp,sp,-32
80004f4c:	ce06                	sw	ra,28(sp)
80004f4e:	c62a                	sw	a0,12(sp)
80004f50:	c42e                	sw	a1,8(sp)
    ptr->IDLE_CFG &= ~(UART_IDLE_CFG_TX_IDLE_EN_MASK
80004f52:	47b2                	lw	a5,12(sp)
80004f54:	43d8                	lw	a4,4(a5)
80004f56:	fc0107b7          	lui	a5,0xfc010
80004f5a:	17fd                	addi	a5,a5,-1 # fc00ffff <__AHB_SRAM_segment_end__+0xbe07fff>
80004f5c:	8f7d                	and	a4,a4,a5
80004f5e:	47b2                	lw	a5,12(sp)
80004f60:	c3d8                	sw	a4,4(a5)
                    | UART_IDLE_CFG_TX_IDLE_THR_MASK
                    | UART_IDLE_CFG_TX_IDLE_COND_MASK);
    ptr->IDLE_CFG |= UART_IDLE_CFG_TX_IDLE_EN_SET(txidle_config.detect_enable)
80004f62:	47b2                	lw	a5,12(sp)
80004f64:	43d8                	lw	a4,4(a5)
80004f66:	00814783          	lbu	a5,8(sp)
80004f6a:	01879693          	slli	a3,a5,0x18
80004f6e:	010007b7          	lui	a5,0x1000
80004f72:	8efd                	and	a3,a3,a5
                    | UART_IDLE_CFG_TX_IDLE_THR_SET(txidle_config.threshold)
80004f74:	00b14783          	lbu	a5,11(sp)
80004f78:	01079613          	slli	a2,a5,0x10
80004f7c:	00ff07b7          	lui	a5,0xff0
80004f80:	8ff1                	and	a5,a5,a2
80004f82:	8edd                	or	a3,a3,a5
                    | UART_IDLE_CFG_TX_IDLE_COND_SET(txidle_config.idle_cond);
80004f84:	00a14783          	lbu	a5,10(sp)
80004f88:	01979613          	slli	a2,a5,0x19
80004f8c:	020007b7          	lui	a5,0x2000
80004f90:	8ff1                	and	a5,a5,a2
80004f92:	8fd5                	or	a5,a5,a3
    ptr->IDLE_CFG |= UART_IDLE_CFG_TX_IDLE_EN_SET(txidle_config.detect_enable)
80004f94:	8f5d                	or	a4,a4,a5
80004f96:	47b2                	lw	a5,12(sp)
80004f98:	c3d8                	sw	a4,4(a5)

    if (txidle_config.detect_irq_enable) {
80004f9a:	00914783          	lbu	a5,9(sp)
80004f9e:	c799                	beqz	a5,80004fac <.L97>
        uart_enable_irq(ptr, uart_intr_tx_line_idle);
80004fa0:	400005b7          	lui	a1,0x40000
80004fa4:	4532                	lw	a0,12(sp)
80004fa6:	4f1020ef          	jal	80007c96 <uart_enable_irq>
80004faa:	a031                	j	80004fb6 <.L98>

80004fac <.L97>:
    } else {
        uart_disable_irq(ptr, uart_intr_tx_line_idle);
80004fac:	400005b7          	lui	a1,0x40000
80004fb0:	4532                	lw	a0,12(sp)
80004fb2:	4c9020ef          	jal	80007c7a <uart_disable_irq>

80004fb6 <.L98>:
    }

    return status_success;
80004fb6:	4781                	li	a5,0
}
80004fb8:	853e                	mv	a0,a5
80004fba:	40f2                	lw	ra,28(sp)
80004fbc:	6105                	addi	sp,sp,32
80004fbe:	8082                	ret

Disassembly of section .text.read_pmp_cfg:

80004fc0 <read_pmp_cfg>:

#define PMP_ENTRY_MAX 16
#define PMA_ENTRY_MAX 16

uint32_t read_pmp_cfg(uint32_t idx)
{
80004fc0:	7179                	addi	sp,sp,-48
80004fc2:	c62a                	sw	a0,12(sp)
    uint32_t pmp_cfg = 0;
80004fc4:	d602                	sw	zero,44(sp)
    switch (idx) {
80004fc6:	4732                	lw	a4,12(sp)
80004fc8:	478d                	li	a5,3
80004fca:	04f70763          	beq	a4,a5,80005018 <.L2>
80004fce:	4732                	lw	a4,12(sp)
80004fd0:	478d                	li	a5,3
80004fd2:	04e7e963          	bltu	a5,a4,80005024 <.L9>
80004fd6:	4732                	lw	a4,12(sp)
80004fd8:	4789                	li	a5,2
80004fda:	02f70963          	beq	a4,a5,8000500c <.L4>
80004fde:	4732                	lw	a4,12(sp)
80004fe0:	4789                	li	a5,2
80004fe2:	04e7e163          	bltu	a5,a4,80005024 <.L9>
80004fe6:	47b2                	lw	a5,12(sp)
80004fe8:	c791                	beqz	a5,80004ff4 <.L5>
80004fea:	4732                	lw	a4,12(sp)
80004fec:	4785                	li	a5,1
80004fee:	00f70963          	beq	a4,a5,80005000 <.L6>
    case 3:
        pmp_cfg = read_csr(CSR_PMPCFG3);
        break;
    default:
        /* Do nothing */
        break;
80004ff2:	a80d                	j	80005024 <.L9>

80004ff4 <.L5>:
        pmp_cfg = read_csr(CSR_PMPCFG0);
80004ff4:	3a0027f3          	csrr	a5,pmpcfg0
80004ff8:	ce3e                	sw	a5,28(sp)
80004ffa:	47f2                	lw	a5,28(sp)

80004ffc <.LBE2>:
80004ffc:	d63e                	sw	a5,44(sp)
        break;
80004ffe:	a025                	j	80005026 <.L7>

80005000 <.L6>:
        pmp_cfg = read_csr(CSR_PMPCFG1);
80005000:	3a1027f3          	csrr	a5,pmpcfg1
80005004:	d03e                	sw	a5,32(sp)
80005006:	5782                	lw	a5,32(sp)

80005008 <.LBE3>:
80005008:	d63e                	sw	a5,44(sp)
        break;
8000500a:	a831                	j	80005026 <.L7>

8000500c <.L4>:
        pmp_cfg = read_csr(CSR_PMPCFG2);
8000500c:	3a2027f3          	csrr	a5,pmpcfg2
80005010:	d23e                	sw	a5,36(sp)
80005012:	5792                	lw	a5,36(sp)

80005014 <.LBE4>:
80005014:	d63e                	sw	a5,44(sp)
        break;
80005016:	a801                	j	80005026 <.L7>

80005018 <.L2>:
        pmp_cfg = read_csr(CSR_PMPCFG3);
80005018:	3a3027f3          	csrr	a5,pmpcfg3
8000501c:	d43e                	sw	a5,40(sp)
8000501e:	57a2                	lw	a5,40(sp)

80005020 <.LBE5>:
80005020:	d63e                	sw	a5,44(sp)
        break;
80005022:	a011                	j	80005026 <.L7>

80005024 <.L9>:
        break;
80005024:	0001                	nop

80005026 <.L7>:
    }
    return pmp_cfg;
80005026:	57b2                	lw	a5,44(sp)
}
80005028:	853e                	mv	a0,a5
8000502a:	6145                	addi	sp,sp,48
8000502c:	8082                	ret

Disassembly of section .text.write_pmp_addr:

8000502e <write_pmp_addr>:
        break;
    }
}

void write_pmp_addr(uint32_t value, uint32_t idx)
{
8000502e:	1141                	addi	sp,sp,-16
80005030:	c62a                	sw	a0,12(sp)
80005032:	c42e                	sw	a1,8(sp)
    switch (idx) {
80005034:	4722                	lw	a4,8(sp)
80005036:	47bd                	li	a5,15
80005038:	08e7ea63          	bltu	a5,a4,800050cc <.L38>
8000503c:	47a2                	lw	a5,8(sp)
8000503e:	00279713          	slli	a4,a5,0x2
80005042:	9e018793          	addi	a5,gp,-1568 # 80003278 <.L21>
80005046:	97ba                	add	a5,a5,a4
80005048:	439c                	lw	a5,0(a5)
8000504a:	8782                	jr	a5

8000504c <.L36>:
    case 0:
        write_csr(CSR_PMPADDR0, value);
8000504c:	47b2                	lw	a5,12(sp)
8000504e:	3b079073          	csrw	pmpaddr0,a5
        break;
80005052:	a8b5                	j	800050ce <.L37>

80005054 <.L35>:
    case 1:
        write_csr(CSR_PMPADDR1, value);
80005054:	47b2                	lw	a5,12(sp)
80005056:	3b179073          	csrw	pmpaddr1,a5
        break;
8000505a:	a895                	j	800050ce <.L37>

8000505c <.L34>:
    case 2:
        write_csr(CSR_PMPADDR2, value);
8000505c:	47b2                	lw	a5,12(sp)
8000505e:	3b279073          	csrw	pmpaddr2,a5
        break;
80005062:	a0b5                	j	800050ce <.L37>

80005064 <.L33>:
    case 3:
        write_csr(CSR_PMPADDR3, value);
80005064:	47b2                	lw	a5,12(sp)
80005066:	3b379073          	csrw	pmpaddr3,a5
        break;
8000506a:	a095                	j	800050ce <.L37>

8000506c <.L32>:
    case 4:
        write_csr(CSR_PMPADDR4, value);
8000506c:	47b2                	lw	a5,12(sp)
8000506e:	3b479073          	csrw	pmpaddr4,a5
        break;
80005072:	a8b1                	j	800050ce <.L37>

80005074 <.L31>:
    case 5:
        write_csr(CSR_PMPADDR5, value);
80005074:	47b2                	lw	a5,12(sp)
80005076:	3b579073          	csrw	pmpaddr5,a5
        break;
8000507a:	a891                	j	800050ce <.L37>

8000507c <.L30>:
    case 6:
        write_csr(CSR_PMPADDR6, value);
8000507c:	47b2                	lw	a5,12(sp)
8000507e:	3b679073          	csrw	pmpaddr6,a5
        break;
80005082:	a0b1                	j	800050ce <.L37>

80005084 <.L29>:
    case 7:
        write_csr(CSR_PMPADDR7, value);
80005084:	47b2                	lw	a5,12(sp)
80005086:	3b779073          	csrw	pmpaddr7,a5
        break;
8000508a:	a091                	j	800050ce <.L37>

8000508c <.L28>:
    case 8:
        write_csr(CSR_PMPADDR8, value);
8000508c:	47b2                	lw	a5,12(sp)
8000508e:	3b879073          	csrw	pmpaddr8,a5
        break;
80005092:	a835                	j	800050ce <.L37>

80005094 <.L27>:
    case 9:
        write_csr(CSR_PMPADDR9, value);
80005094:	47b2                	lw	a5,12(sp)
80005096:	3b979073          	csrw	pmpaddr9,a5
        break;
8000509a:	a815                	j	800050ce <.L37>

8000509c <.L26>:
    case 10:
        write_csr(CSR_PMPADDR10, value);
8000509c:	47b2                	lw	a5,12(sp)
8000509e:	3ba79073          	csrw	pmpaddr10,a5
        break;
800050a2:	a035                	j	800050ce <.L37>

800050a4 <.L25>:
    case 11:
        write_csr(CSR_PMPADDR11, value);
800050a4:	47b2                	lw	a5,12(sp)
800050a6:	3bb79073          	csrw	pmpaddr11,a5
        break;
800050aa:	a015                	j	800050ce <.L37>

800050ac <.L24>:
    case 12:
        write_csr(CSR_PMPADDR12, value);
800050ac:	47b2                	lw	a5,12(sp)
800050ae:	3bc79073          	csrw	pmpaddr12,a5
        break;
800050b2:	a831                	j	800050ce <.L37>

800050b4 <.L23>:
    case 13:
        write_csr(CSR_PMPADDR13, value);
800050b4:	47b2                	lw	a5,12(sp)
800050b6:	3bd79073          	csrw	pmpaddr13,a5
        break;
800050ba:	a811                	j	800050ce <.L37>

800050bc <.L22>:
    case 14:
        write_csr(CSR_PMPADDR14, value);
800050bc:	47b2                	lw	a5,12(sp)
800050be:	3be79073          	csrw	pmpaddr14,a5
        break;
800050c2:	a031                	j	800050ce <.L37>

800050c4 <.L20>:
    case 15:
        write_csr(CSR_PMPADDR15, value);
800050c4:	47b2                	lw	a5,12(sp)
800050c6:	3bf79073          	csrw	pmpaddr15,a5
        break;
800050ca:	a011                	j	800050ce <.L37>

800050cc <.L38>:
    default:
        /* Do nothing */
        break;
800050cc:	0001                	nop

800050ce <.L37>:
    }
}
800050ce:	0001                	nop
800050d0:	0141                	addi	sp,sp,16
800050d2:	8082                	ret

Disassembly of section .text.read_pma_cfg:

800050d4 <read_pma_cfg>:
    return status_success;
}

#if (!defined(PMP_SUPPORT_PMA)) || (defined(PMP_SUPPORT_PMA) && (PMP_SUPPORT_PMA == 1))
uint32_t read_pma_cfg(uint32_t idx)
{
800050d4:	7179                	addi	sp,sp,-48
800050d6:	c62a                	sw	a0,12(sp)
    uint32_t pma_cfg = 0;
800050d8:	d602                	sw	zero,44(sp)
    switch (idx) {
800050da:	4732                	lw	a4,12(sp)
800050dc:	478d                	li	a5,3
800050de:	04f70763          	beq	a4,a5,8000512c <.L73>
800050e2:	4732                	lw	a4,12(sp)
800050e4:	478d                	li	a5,3
800050e6:	04e7e963          	bltu	a5,a4,80005138 <.L80>
800050ea:	4732                	lw	a4,12(sp)
800050ec:	4789                	li	a5,2
800050ee:	02f70963          	beq	a4,a5,80005120 <.L75>
800050f2:	4732                	lw	a4,12(sp)
800050f4:	4789                	li	a5,2
800050f6:	04e7e163          	bltu	a5,a4,80005138 <.L80>
800050fa:	47b2                	lw	a5,12(sp)
800050fc:	c791                	beqz	a5,80005108 <.L76>
800050fe:	4732                	lw	a4,12(sp)
80005100:	4785                	li	a5,1
80005102:	00f70963          	beq	a4,a5,80005114 <.L77>
    case 3:
        pma_cfg = read_csr(CSR_PMACFG3);
        break;
    default:
        /* Do nothing */
        break;
80005106:	a80d                	j	80005138 <.L80>

80005108 <.L76>:
        pma_cfg = read_csr(CSR_PMACFG0);
80005108:	bc0027f3          	csrr	a5,0xbc0
8000510c:	ce3e                	sw	a5,28(sp)
8000510e:	47f2                	lw	a5,28(sp)

80005110 <.LBE24>:
80005110:	d63e                	sw	a5,44(sp)
        break;
80005112:	a025                	j	8000513a <.L78>

80005114 <.L77>:
        pma_cfg = read_csr(CSR_PMACFG1);
80005114:	bc1027f3          	csrr	a5,0xbc1
80005118:	d03e                	sw	a5,32(sp)
8000511a:	5782                	lw	a5,32(sp)

8000511c <.LBE25>:
8000511c:	d63e                	sw	a5,44(sp)
        break;
8000511e:	a831                	j	8000513a <.L78>

80005120 <.L75>:
        pma_cfg = read_csr(CSR_PMACFG2);
80005120:	bc2027f3          	csrr	a5,0xbc2
80005124:	d23e                	sw	a5,36(sp)
80005126:	5792                	lw	a5,36(sp)

80005128 <.LBE26>:
80005128:	d63e                	sw	a5,44(sp)
        break;
8000512a:	a801                	j	8000513a <.L78>

8000512c <.L73>:
        pma_cfg = read_csr(CSR_PMACFG3);
8000512c:	bc3027f3          	csrr	a5,0xbc3
80005130:	d43e                	sw	a5,40(sp)
80005132:	57a2                	lw	a5,40(sp)

80005134 <.LBE27>:
80005134:	d63e                	sw	a5,44(sp)
        break;
80005136:	a011                	j	8000513a <.L78>

80005138 <.L80>:
        break;
80005138:	0001                	nop

8000513a <.L78>:
    }
    return pma_cfg;
8000513a:	57b2                	lw	a5,44(sp)
}
8000513c:	853e                	mv	a0,a5
8000513e:	6145                	addi	sp,sp,48
80005140:	8082                	ret

Disassembly of section .text.write_pma_addr:

80005142 <write_pma_addr>:
        /* Do nothing */
        break;
    }
}
void write_pma_addr(uint32_t value, uint32_t idx)
{
80005142:	1141                	addi	sp,sp,-16
80005144:	c62a                	sw	a0,12(sp)
80005146:	c42e                	sw	a1,8(sp)
    switch (idx) {
80005148:	4722                	lw	a4,8(sp)
8000514a:	47bd                	li	a5,15
8000514c:	08e7ea63          	bltu	a5,a4,800051e0 <.L109>
80005150:	47a2                	lw	a5,8(sp)
80005152:	00279713          	slli	a4,a5,0x2
80005156:	a2018793          	addi	a5,gp,-1504 # 800032b8 <.L92>
8000515a:	97ba                	add	a5,a5,a4
8000515c:	439c                	lw	a5,0(a5)
8000515e:	8782                	jr	a5

80005160 <.L107>:
    case 0:
        write_csr(CSR_PMAADDR0, value);
80005160:	47b2                	lw	a5,12(sp)
80005162:	bd079073          	csrw	0xbd0,a5
        break;
80005166:	a8b5                	j	800051e2 <.L108>

80005168 <.L106>:
    case 1:
        write_csr(CSR_PMAADDR1, value);
80005168:	47b2                	lw	a5,12(sp)
8000516a:	bd179073          	csrw	0xbd1,a5
        break;
8000516e:	a895                	j	800051e2 <.L108>

80005170 <.L105>:
    case 2:
        write_csr(CSR_PMAADDR2, value);
80005170:	47b2                	lw	a5,12(sp)
80005172:	bd279073          	csrw	0xbd2,a5
        break;
80005176:	a0b5                	j	800051e2 <.L108>

80005178 <.L104>:
    case 3:
        write_csr(CSR_PMAADDR3, value);
80005178:	47b2                	lw	a5,12(sp)
8000517a:	bd379073          	csrw	0xbd3,a5
        break;
8000517e:	a095                	j	800051e2 <.L108>

80005180 <.L103>:
    case 4:
        write_csr(CSR_PMAADDR4, value);
80005180:	47b2                	lw	a5,12(sp)
80005182:	bd479073          	csrw	0xbd4,a5
        break;
80005186:	a8b1                	j	800051e2 <.L108>

80005188 <.L102>:
    case 5:
        write_csr(CSR_PMAADDR5, value);
80005188:	47b2                	lw	a5,12(sp)
8000518a:	bd579073          	csrw	0xbd5,a5
        break;
8000518e:	a891                	j	800051e2 <.L108>

80005190 <.L101>:
    case 6:
        write_csr(CSR_PMAADDR6, value);
80005190:	47b2                	lw	a5,12(sp)
80005192:	bd679073          	csrw	0xbd6,a5
        break;
80005196:	a0b1                	j	800051e2 <.L108>

80005198 <.L100>:
    case 7:
        write_csr(CSR_PMAADDR7, value);
80005198:	47b2                	lw	a5,12(sp)
8000519a:	bd779073          	csrw	0xbd7,a5
        break;
8000519e:	a091                	j	800051e2 <.L108>

800051a0 <.L99>:
    case 8:
        write_csr(CSR_PMAADDR8, value);
800051a0:	47b2                	lw	a5,12(sp)
800051a2:	bd879073          	csrw	0xbd8,a5
        break;
800051a6:	a835                	j	800051e2 <.L108>

800051a8 <.L98>:
    case 9:
        write_csr(CSR_PMAADDR9, value);
800051a8:	47b2                	lw	a5,12(sp)
800051aa:	bd979073          	csrw	0xbd9,a5
        break;
800051ae:	a815                	j	800051e2 <.L108>

800051b0 <.L97>:
    case 10:
        write_csr(CSR_PMAADDR10, value);
800051b0:	47b2                	lw	a5,12(sp)
800051b2:	bda79073          	csrw	0xbda,a5
        break;
800051b6:	a035                	j	800051e2 <.L108>

800051b8 <.L96>:
    case 11:
        write_csr(CSR_PMAADDR11, value);
800051b8:	47b2                	lw	a5,12(sp)
800051ba:	bdb79073          	csrw	0xbdb,a5
        break;
800051be:	a015                	j	800051e2 <.L108>

800051c0 <.L95>:
    case 12:
        write_csr(CSR_PMAADDR12, value);
800051c0:	47b2                	lw	a5,12(sp)
800051c2:	bdc79073          	csrw	0xbdc,a5
        break;
800051c6:	a831                	j	800051e2 <.L108>

800051c8 <.L94>:
    case 13:
        write_csr(CSR_PMAADDR13, value);
800051c8:	47b2                	lw	a5,12(sp)
800051ca:	bdd79073          	csrw	0xbdd,a5
        break;
800051ce:	a811                	j	800051e2 <.L108>

800051d0 <.L93>:
    case 14:
        write_csr(CSR_PMAADDR14, value);
800051d0:	47b2                	lw	a5,12(sp)
800051d2:	bde79073          	csrw	0xbde,a5
        break;
800051d6:	a031                	j	800051e2 <.L108>

800051d8 <.L91>:
    case 15:
        write_csr(CSR_PMAADDR15, value);
800051d8:	47b2                	lw	a5,12(sp)
800051da:	bdf79073          	csrw	0xbdf,a5
        break;
800051de:	a011                	j	800051e2 <.L108>

800051e0 <.L109>:
    default:
        /* Do nothing */
        break;
800051e0:	0001                	nop

800051e2 <.L108>:
    }
}
800051e2:	0001                	nop
800051e4:	0141                	addi	sp,sp,16
800051e6:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_unlock:

800051e8 <pwmv2_shadow_register_unlock>:
{
800051e8:	1141                	addi	sp,sp,-16
800051ea:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL0 = PWM_UNLOCK_KEY;
800051ec:	47b2                	lw	a5,12(sp)
800051ee:	b0382737          	lui	a4,0xb0382
800051f2:	60770713          	addi	a4,a4,1543 # b0382607 <__FLASH_segment_end__+0x2f382607>
800051f6:	c398                	sw	a4,0(a5)
}
800051f8:	0001                	nop
800051fa:	0141                	addi	sp,sp,16
800051fc:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_trigmux:

800051fe <pwmv2_select_cmp_trigmux>:
{
800051fe:	1141                	addi	sp,sp,-16
80005200:	c62a                	sw	a0,12(sp)
80005202:	87ae                	mv	a5,a1
80005204:	8732                	mv	a4,a2
80005206:	00f105a3          	sb	a5,11(sp)
8000520a:	87ba                	mv	a5,a4
8000520c:	00f10523          	sb	a5,10(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_TRIG_SEL_MASK) | PWMV2_CMP_CFG_CMP_TRIG_SEL_SET(trig_index);
80005210:	00b14783          	lbu	a5,11(sp)
80005214:	4732                	lw	a4,12(sp)
80005216:	08078793          	addi	a5,a5,128 # 2000080 <_extram_size+0x80>
8000521a:	0792                	slli	a5,a5,0x4
8000521c:	97ba                	add	a5,a5,a4
8000521e:	4398                	lw	a4,0(a5)
80005220:	900007b7          	lui	a5,0x90000
80005224:	17fd                	addi	a5,a5,-1 # 8fffffff <__FLASH_segment_end__+0xeffffff>
80005226:	00f776b3          	and	a3,a4,a5
8000522a:	00a14783          	lbu	a5,10(sp)
8000522e:	01c79713          	slli	a4,a5,0x1c
80005232:	700007b7          	lui	a5,0x70000
80005236:	8f7d                	and	a4,a4,a5
80005238:	00b14783          	lbu	a5,11(sp)
8000523c:	8f55                	or	a4,a4,a3
8000523e:	46b2                	lw	a3,12(sp)
80005240:	08078793          	addi	a5,a5,128 # 70000080 <_extram_size+0x6e000080>
80005244:	0792                	slli	a5,a5,0x4
80005246:	97b6                	add	a5,a5,a3
80005248:	c398                	sw	a4,0(a5)
}
8000524a:	0001                	nop
8000524c:	0141                	addi	sp,sp,16
8000524e:	8082                	ret

Disassembly of section .text.pwmv2_cmp_update_trig_time:

80005250 <pwmv2_cmp_update_trig_time>:
{
80005250:	1141                	addi	sp,sp,-16
80005252:	c62a                	sw	a0,12(sp)
80005254:	87ae                	mv	a5,a1
80005256:	8732                	mv	a4,a2
80005258:	00f105a3          	sb	a5,11(sp)
8000525c:	87ba                	mv	a5,a4
8000525e:	00f10523          	sb	a5,10(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_UPDATE_TIME_MASK) | PWMV2_CMP_CFG_CMP_UPDATE_TIME_SET(trig_time);
80005262:	00b14783          	lbu	a5,11(sp)
80005266:	4732                	lw	a4,12(sp)
80005268:	08078793          	addi	a5,a5,128
8000526c:	0792                	slli	a5,a5,0x4
8000526e:	97ba                	add	a5,a5,a4
80005270:	4398                	lw	a4,0(a5)
80005272:	f90007b7          	lui	a5,0xf9000
80005276:	17fd                	addi	a5,a5,-1 # f8ffffff <__AHB_SRAM_segment_end__+0x8df7fff>
80005278:	00f776b3          	and	a3,a4,a5
8000527c:	00a14783          	lbu	a5,10(sp)
80005280:	01879713          	slli	a4,a5,0x18
80005284:	070007b7          	lui	a5,0x7000
80005288:	8f7d                	and	a4,a4,a5
8000528a:	00b14783          	lbu	a5,11(sp)
8000528e:	8f55                	or	a4,a4,a3
80005290:	46b2                	lw	a3,12(sp)
80005292:	08078793          	addi	a5,a5,128 # 7000080 <_extram_size+0x5000080>
80005296:	0792                	slli	a5,a5,0x4
80005298:	97b6                	add	a5,a5,a3
8000529a:	c398                	sw	a4,0(a5)
}
8000529c:	0001                	nop
8000529e:	0141                	addi	sp,sp,16
800052a0:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_source:

800052a2 <pwmv2_select_cmp_source>:
{
800052a2:	1141                	addi	sp,sp,-16
800052a4:	c62a                	sw	a0,12(sp)
800052a6:	87ae                	mv	a5,a1
800052a8:	8736                	mv	a4,a3
800052aa:	00f105a3          	sb	a5,11(sp)
800052ae:	87b2                	mv	a5,a2
800052b0:	00f10523          	sb	a5,10(sp)
800052b4:	87ba                	mv	a5,a4
800052b6:	00f104a3          	sb	a5,9(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_IN_SEL_MASK) | PWMV2_CMP_CFG_CMP_IN_SEL_SET((cmp_sel + index));
800052ba:	00b14783          	lbu	a5,11(sp)
800052be:	4732                	lw	a4,12(sp)
800052c0:	08078793          	addi	a5,a5,128
800052c4:	0792                	slli	a5,a5,0x4
800052c6:	97ba                	add	a5,a5,a4
800052c8:	4398                	lw	a4,0(a5)
800052ca:	ffc107b7          	lui	a5,0xffc10
800052ce:	17fd                	addi	a5,a5,-1 # ffc0ffff <__AHB_SRAM_segment_end__+0xfa07fff>
800052d0:	00f776b3          	and	a3,a4,a5
800052d4:	00a14703          	lbu	a4,10(sp)
800052d8:	00914783          	lbu	a5,9(sp)
800052dc:	97ba                	add	a5,a5,a4
800052de:	01079713          	slli	a4,a5,0x10
800052e2:	003f07b7          	lui	a5,0x3f0
800052e6:	8f7d                	and	a4,a4,a5
800052e8:	00b14783          	lbu	a5,11(sp)
800052ec:	8f55                	or	a4,a4,a3
800052ee:	46b2                	lw	a3,12(sp)
800052f0:	08078793          	addi	a5,a5,128 # 3f0080 <__DLM_segment_end__+0x1b0080>
800052f4:	0792                	slli	a5,a5,0x4
800052f6:	97b6                	add	a5,a5,a3
800052f8:	c398                	sw	a4,0(a5)
}
800052fa:	0001                	nop
800052fc:	0141                	addi	sp,sp,16
800052fe:	8082                	ret

Disassembly of section .text.pwmv2_cmp_select_counter:

80005300 <pwmv2_cmp_select_counter>:
{
80005300:	1141                	addi	sp,sp,-16
80005302:	c62a                	sw	a0,12(sp)
80005304:	87ae                	mv	a5,a1
80005306:	8732                	mv	a4,a2
80005308:	00f105a3          	sb	a5,11(sp)
8000530c:	87ba                	mv	a5,a4
8000530e:	00f10523          	sb	a5,10(sp)
    if (cmp_index >= 16) {
80005312:	00b14703          	lbu	a4,11(sp)
80005316:	47bd                	li	a5,15
80005318:	02e7fc63          	bgeu	a5,a4,80005350 <.L10>
        pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_CNT_MASK) | PWMV2_CMP_CFG_CMP_CNT_SET((counter_index));
8000531c:	00b14783          	lbu	a5,11(sp)
80005320:	4732                	lw	a4,12(sp)
80005322:	08078793          	addi	a5,a5,128
80005326:	0792                	slli	a5,a5,0x4
80005328:	97ba                	add	a5,a5,a4
8000532a:	4398                	lw	a4,0(a5)
8000532c:	77d1                	lui	a5,0xffff4
8000532e:	17fd                	addi	a5,a5,-1 # ffff3fff <__AHB_SRAM_segment_end__+0xfdebfff>
80005330:	00f776b3          	and	a3,a4,a5
80005334:	00a14783          	lbu	a5,10(sp)
80005338:	07ba                	slli	a5,a5,0xe
8000533a:	0807c733          	zext.h	a4,a5
8000533e:	00b14783          	lbu	a5,11(sp)
80005342:	8f55                	or	a4,a4,a3
80005344:	46b2                	lw	a3,12(sp)
80005346:	08078793          	addi	a5,a5,128
8000534a:	0792                	slli	a5,a5,0x4
8000534c:	97b6                	add	a5,a5,a3
8000534e:	c398                	sw	a4,0(a5)

80005350 <.L10>:
}
80005350:	0001                	nop
80005352:	0141                	addi	sp,sp,16
80005354:	8082                	ret

Disassembly of section .text.pwmv2_config_async_fault_source:

80005356 <pwmv2_config_async_fault_source>:
        pwmv2_shadow_register_lock(pwm_x);
    }
}

void pwmv2_config_async_fault_source(PWMV2_Type *pwm_x, pwm_channel_t index, pwmv2_async_fault_source_config_t *config)
{
80005356:	1141                	addi	sp,sp,-16
80005358:	c62a                	sw	a0,12(sp)
8000535a:	87ae                	mv	a5,a1
8000535c:	c232                	sw	a2,4(sp)
8000535e:	00f105a3          	sb	a5,11(sp)
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
80005362:	00b14783          	lbu	a5,11(sp)
80005366:	4732                	lw	a4,12(sp)
80005368:	07c1                	addi	a5,a5,16
8000536a:	0792                	slli	a5,a5,0x4
8000536c:	97ba                	add	a5,a5,a4
8000536e:	4398                	lw	a4,0(a5)
80005370:	77fd                	lui	a5,0xfffff
80005372:	0bf78793          	addi	a5,a5,191 # fffff0bf <__AHB_SRAM_segment_end__+0xfdf70bf>
80005376:	8f7d                	and	a4,a4,a5
        | PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_SET(config->async_signal_from_pad_index)
80005378:	4792                	lw	a5,4(sp)
8000537a:	0007c783          	lbu	a5,0(a5)
8000537e:	00879693          	slli	a3,a5,0x8
80005382:	6785                	lui	a5,0x1
80005384:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
80005388:	8ff5                	and	a5,a5,a3
8000538a:	00f766b3          	or	a3,a4,a5
        | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_SET(config->fault_async_pad_level);
8000538e:	4792                	lw	a5,4(sp)
80005390:	0017c783          	lbu	a5,1(a5)
80005394:	079a                	slli	a5,a5,0x6
80005396:	0407f713          	andi	a4,a5,64
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
8000539a:	00b14783          	lbu	a5,11(sp)
        | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_SET(config->fault_async_pad_level);
8000539e:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
800053a0:	46b2                	lw	a3,12(sp)
800053a2:	07c1                	addi	a5,a5,16
800053a4:	0792                	slli	a5,a5,0x4
800053a6:	97b6                	add	a5,a5,a3
800053a8:	c398                	sw	a4,0(a5)
}
800053aa:	0001                	nop
800053ac:	0141                	addi	sp,sp,16
800053ae:	8082                	ret

Disassembly of section .text.pwmv2_config_pwm:

800053b0 <pwmv2_config_pwm>:

void pwmv2_config_pwm(PWMV2_Type *pwm_x, pwm_channel_t index,
                                  pwmv2_config_t *config, bool enable_pair_mode)
{
800053b0:	1101                	addi	sp,sp,-32
800053b2:	ce06                	sw	ra,28(sp)
800053b4:	c62a                	sw	a0,12(sp)
800053b6:	87ae                	mv	a5,a1
800053b8:	c232                	sw	a2,4(sp)
800053ba:	8736                	mv	a4,a3
800053bc:	00f105a3          	sb	a5,11(sp)
800053c0:	87ba                	mv	a5,a4
800053c2:	00f10523          	sb	a5,10(sp)
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
800053c6:	4792                	lw	a5,4(sp)
800053c8:	0047c783          	lbu	a5,4(a5)
800053cc:	01879713          	slli	a4,a5,0x18
800053d0:	010007b7          	lui	a5,0x1000
800053d4:	8f7d                	and	a4,a4,a5
                            PWMV2_PWM_CFG0_OUT_POLARITY_SET(config->invert_output) |
800053d6:	4792                	lw	a5,4(sp)
800053d8:	0037c783          	lbu	a5,3(a5) # 1000003 <_flash_size+0x3>
800053dc:	0786                	slli	a5,a5,0x1
800053de:	8b89                	andi	a5,a5,2
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
800053e0:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_FAULT_EN_ASYNC_SET(config->enable_async_fault) |
800053e2:	4792                	lw	a5,4(sp)
800053e4:	0017c783          	lbu	a5,1(a5)
800053e8:	0796                	slli	a5,a5,0x5
800053ea:	0207f793          	andi	a5,a5,32
                            PWMV2_PWM_CFG0_OUT_POLARITY_SET(config->invert_output) |
800053ee:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_FAULT_EN_SYNC_SET(config->enable_sync_fault) |
800053f0:	4792                	lw	a5,4(sp)
800053f2:	0027c783          	lbu	a5,2(a5)
800053f6:	0792                	slli	a5,a5,0x4
800053f8:	8bc1                	andi	a5,a5,16
                            PWMV2_PWM_CFG0_FAULT_EN_ASYNC_SET(config->enable_async_fault) |
800053fa:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_POL_UPDATE_SEL_SET(config->update_polarity_time) |
800053fc:	4792                	lw	a5,4(sp)
800053fe:	0087c783          	lbu	a5,8(a5)
80005402:	078a                	slli	a5,a5,0x2
80005404:	8b91                	andi	a5,a5,4
                            PWMV2_PWM_CFG0_FAULT_EN_SYNC_SET(config->enable_sync_fault) |
80005406:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_POLARITY_OPT0_SET(config->enable_polarity_shadow);
80005408:	4792                	lw	a5,4(sp)
8000540a:	0057c783          	lbu	a5,5(a5)
8000540e:	86be                	mv	a3,a5
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
80005410:	00b14783          	lbu	a5,11(sp)
                            PWMV2_PWM_CFG0_POL_UPDATE_SEL_SET(config->update_polarity_time) |
80005414:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
80005416:	46b2                	lw	a3,12(sp)
80005418:	07c1                	addi	a5,a5,16
8000541a:	0792                	slli	a5,a5,0x4
8000541c:	97b6                	add	a5,a5,a3
8000541e:	c398                	sw	a4,0(a5)
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
80005420:	4792                	lw	a5,4(sp)
80005422:	0007c783          	lbu	a5,0(a5)
80005426:	01c79713          	slli	a4,a5,0x1c
8000542a:	100007b7          	lui	a5,0x10000
8000542e:	8f7d                	and	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_UPDATE_TIME_SET(config->force_shadow_trigger) |
80005430:	4792                	lw	a5,4(sp)
80005432:	00f7c783          	lbu	a5,15(a5) # 1000000f <_extram_size+0xe00000f>
80005436:	01a79693          	slli	a3,a5,0x1a
8000543a:	0c0007b7          	lui	a5,0xc000
8000543e:	8ff5                	and	a5,a5,a3
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
80005440:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FAULT_MODE_SET(config->fault_mode) |
80005442:	4792                	lw	a5,4(sp)
80005444:	00b7c783          	lbu	a5,11(a5) # c00000b <_extram_size+0xa00000b>
80005448:	01879693          	slli	a3,a5,0x18
8000544c:	030007b7          	lui	a5,0x3000
80005450:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FORCE_UPDATE_TIME_SET(config->force_shadow_trigger) |
80005452:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FAULT_REC_TIME_SET(config->fault_recovery_trigger) |
80005454:	4792                	lw	a5,4(sp)
80005456:	00c7c783          	lbu	a5,12(a5) # 300000c <_extram_size+0x100000c>
8000545a:	01679693          	slli	a3,a5,0x16
8000545e:	00c007b7          	lui	a5,0xc00
80005462:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FAULT_MODE_SET(config->fault_mode) |
80005464:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_PAIR_MODE_SET(enable_pair_mode) |
80005466:	00a14783          	lbu	a5,10(sp)
8000546a:	01479693          	slli	a3,a5,0x14
8000546e:	001007b7          	lui	a5,0x100
80005472:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FAULT_REC_TIME_SET(config->fault_recovery_trigger) |
80005474:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_PWM_LOGIC_SET(config->logic) |
80005476:	4792                	lw	a5,4(sp)
80005478:	0097c783          	lbu	a5,9(a5) # 100009 <__AXI_SRAM_segment_size__+0x80009>
8000547c:	01279693          	slli	a3,a5,0x12
80005480:	000c07b7          	lui	a5,0xc0
80005484:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_PAIR_MODE_SET(enable_pair_mode) |
80005486:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_TIME_SET(config->force_trigger) |
80005488:	4792                	lw	a5,4(sp)
8000548a:	0117c783          	lbu	a5,17(a5) # c0011 <__AXI_SRAM_segment_size__+0x40011>
8000548e:	01079693          	slli	a3,a5,0x10
80005492:	000307b7          	lui	a5,0x30
80005496:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_PWM_LOGIC_SET(config->logic) |
80005498:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_TRIG_SEL_SET(config->force_shadow_trigmux_index) |
8000549a:	4792                	lw	a5,4(sp)
8000549c:	00e7c783          	lbu	a5,14(a5) # 3000e <__AHB_SRAM_segment_size__+0x2800e>
800054a0:	00c79693          	slli	a3,a5,0xc
800054a4:	679d                	lui	a5,0x7
800054a6:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FORCE_TIME_SET(config->force_trigger) |
800054a8:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_ACT_SEL_SET(config->force_trigmux_index) |
800054aa:	4792                	lw	a5,4(sp)
800054ac:	0107c783          	lbu	a5,16(a5) # 7010 <__HEAPSIZE__+0x3010>
800054b0:	07a2                	slli	a5,a5,0x8
800054b2:	7007f793          	andi	a5,a5,1792
                            PWMV2_PWM_CFG1_FORCE_TRIG_SEL_SET(config->force_shadow_trigmux_index) |
800054b6:	00f766b3          	or	a3,a4,a5
                            PWMV2_PWM_CFG1_FAULT_REC_SEL_SET(config->fault_recovery_trigmux_index);
800054ba:	4792                	lw	a5,4(sp)
800054bc:	00d7c783          	lbu	a5,13(a5)
800054c0:	0077f713          	andi	a4,a5,7
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
800054c4:	00b14783          	lbu	a5,11(sp)
                            PWMV2_PWM_CFG1_FORCE_ACT_SEL_SET(config->force_trigmux_index) |
800054c8:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
800054ca:	46b2                	lw	a3,12(sp)
800054cc:	07c1                	addi	a5,a5,16
800054ce:	0792                	slli	a5,a5,0x4
800054d0:	97b6                	add	a5,a5,a3
800054d2:	c3d8                	sw	a4,4(a5)
    pwmv2_config_async_fault_source(pwm_x, index, &config->async_fault_source);
800054d4:	4792                	lw	a5,4(sp)
800054d6:	00678713          	addi	a4,a5,6
800054da:	00b14783          	lbu	a5,11(sp)
800054de:	863a                	mv	a2,a4
800054e0:	85be                	mv	a1,a5
800054e2:	4532                	lw	a0,12(sp)
800054e4:	3d8d                	jal	80005356 <pwmv2_config_async_fault_source>
    if (enable_pair_mode) {
800054e6:	00a14783          	lbu	a5,10(sp)
800054ea:	cf99                	beqz	a5,80005508 <.L28>
        pwmv2_set_dead_area_hrpwm(pwm_x, index, (uint16_t)config->dead_zone_in_half_cycle, config->dead_zone_hrpwm);
800054ec:	4792                	lw	a5,4(sp)
800054ee:	4bdc                	lw	a5,20(a5)
800054f0:	0807c733          	zext.h	a4,a5
800054f4:	4792                	lw	a5,4(sp)
800054f6:	0187c683          	lbu	a3,24(a5)
800054fa:	00b14783          	lbu	a5,11(sp)
800054fe:	863a                	mv	a2,a4
80005500:	85be                	mv	a1,a5
80005502:	4532                	lw	a0,12(sp)
80005504:	54f020ef          	jal	80008252 <pwmv2_set_dead_area_hrpwm>

80005508 <.L28>:
    }
}
80005508:	0001                	nop
8000550a:	40f2                	lw	ra,28(sp)
8000550c:	6105                	addi	sp,sp,32
8000550e:	8082                	ret

Disassembly of section .text.adc16_get_default_config:

80005510 <adc16_get_default_config>:
#ifndef ADC16_RETRY_TO_GET_RESULT_COUNT
#define ADC16_RETRY_TO_GET_RESULT_COUNT (100U)
#endif

void adc16_get_default_config(adc16_config_t *config)
{
80005510:	1141                	addi	sp,sp,-16
80005512:	c62a                	sw	a0,12(sp)
    config->res                = adc16_res_16_bits;
80005514:	47b2                	lw	a5,12(sp)
80005516:	4755                	li	a4,21
80005518:	00e78023          	sb	a4,0(a5)
    config->conv_mode          = adc16_conv_mode_oneshot;
8000551c:	47b2                	lw	a5,12(sp)
8000551e:	000780a3          	sb	zero,1(a5)
    config->adc_clk_div        = adc16_clock_divider_1;
80005522:	47b2                	lw	a5,12(sp)
80005524:	4705                	li	a4,1
80005526:	c3d8                	sw	a4,4(a5)
    config->wait_dis           = true;
80005528:	47b2                	lw	a5,12(sp)
8000552a:	4705                	li	a4,1
8000552c:	00e784a3          	sb	a4,9(a5)
    config->sel_sync_ahb       = true;
80005530:	47b2                	lw	a5,12(sp)
80005532:	4705                	li	a4,1
80005534:	00e78523          	sb	a4,10(a5)
    config->port3_realtime     = false;
80005538:	47b2                	lw	a5,12(sp)
8000553a:	00078423          	sb	zero,8(a5)
    config->adc_ahb_en         = false;
8000553e:	47b2                	lw	a5,12(sp)
80005540:	000785a3          	sb	zero,11(a5)
}
80005544:	0001                	nop
80005546:	0141                	addi	sp,sp,16
80005548:	8082                	ret

Disassembly of section .text.pcfg_dcdc_switch_to_dcm_mode:

8000554a <pcfg_dcdc_switch_to_dcm_mode>:
    ptr->DCDC_LPMODE = (ptr->DCDC_LPMODE & ~PCFG_DCDC_LPMODE_STBY_VOLT_MASK) | PCFG_DCDC_LPMODE_STBY_VOLT_SET(mv);
    return stat;
}

void pcfg_dcdc_switch_to_dcm_mode(PCFG_Type *ptr)
{
8000554a:	7139                	addi	sp,sp,-64
8000554c:	c62a                	sw	a0,12(sp)
    const uint8_t pcfc_dcdc_min_duty_cycle[] = {
8000554e:	a6018793          	addi	a5,gp,-1440 # 800032f8 <.LC0>
80005552:	0007a883          	lw	a7,0(a5)
80005556:	0047a803          	lw	a6,4(a5)
8000555a:	4788                	lw	a0,8(a5)
8000555c:	47cc                	lw	a1,12(a5)
8000555e:	4b90                	lw	a2,16(a5)
80005560:	4bd4                	lw	a3,20(a5)
80005562:	4f98                	lw	a4,24(a5)
80005564:	4fdc                	lw	a5,28(a5)
80005566:	ce46                	sw	a7,28(sp)
80005568:	d042                	sw	a6,32(sp)
8000556a:	d22a                	sw	a0,36(sp)
8000556c:	d42e                	sw	a1,40(sp)
8000556e:	d632                	sw	a2,44(sp)
80005570:	d836                	sw	a3,48(sp)
80005572:	da3a                	sw	a4,52(sp)
80005574:	dc3e                	sw	a5,56(sp)
        0x76, 0x78, 0x78, 0x78, 0x78, 0x7A, 0x7A, 0x7A,
        0x7A, 0x7C, 0x7C, 0x7C, 0x7E, 0x7E, 0x7E, 0x7E
    };
    uint16_t voltage;

    ptr->DCDC_MODE |= 0x77000u;
80005576:	47b2                	lw	a5,12(sp)
80005578:	4b98                	lw	a4,16(a5)
8000557a:	000777b7          	lui	a5,0x77
8000557e:	8f5d                	or	a4,a4,a5
80005580:	47b2                	lw	a5,12(sp)
80005582:	cb98                	sw	a4,16(a5)
    ptr->DCDC_ADVMODE = (ptr->DCDC_ADVMODE & ~0x73F0067u) | 0x4120067u;
80005584:	47b2                	lw	a5,12(sp)
80005586:	5398                	lw	a4,32(a5)
80005588:	f8c107b7          	lui	a5,0xf8c10
8000558c:	f9878793          	addi	a5,a5,-104 # f8c0ff98 <__AHB_SRAM_segment_end__+0x8a07f98>
80005590:	8f7d                	and	a4,a4,a5
80005592:	041207b7          	lui	a5,0x4120
80005596:	06778793          	addi	a5,a5,103 # 4120067 <_extram_size+0x2120067>
8000559a:	8f5d                	or	a4,a4,a5
8000559c:	47b2                	lw	a5,12(sp)
8000559e:	d398                	sw	a4,32(a5)
    ptr->DCDC_PROT &= ~PCFG_DCDC_PROT_SHORT_CURRENT_MASK;
800055a0:	47b2                	lw	a5,12(sp)
800055a2:	4f9c                	lw	a5,24(a5)
800055a4:	fef7f713          	andi	a4,a5,-17
800055a8:	47b2                	lw	a5,12(sp)
800055aa:	cf98                	sw	a4,24(a5)
    ptr->DCDC_PROT |= PCFG_DCDC_PROT_DISABLE_SHORT_MASK;
800055ac:	47b2                	lw	a5,12(sp)
800055ae:	4f9c                	lw	a5,24(a5)
800055b0:	0807e713          	ori	a4,a5,128
800055b4:	47b2                	lw	a5,12(sp)
800055b6:	cf98                	sw	a4,24(a5)
    ptr->DCDC_MISC = 0x100000u;
800055b8:	47b2                	lw	a5,12(sp)
800055ba:	00100737          	lui	a4,0x100
800055be:	d798                	sw	a4,40(a5)
    voltage = PCFG_DCDC_MODE_VOLT_GET(ptr->DCDC_MODE);
800055c0:	47b2                	lw	a5,12(sp)
800055c2:	4b9c                	lw	a5,16(a5)
800055c4:	0807c733          	zext.h	a4,a5
800055c8:	6785                	lui	a5,0x1
800055ca:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
800055cc:	8ff9                	and	a5,a5,a4
800055ce:	02f11f23          	sh	a5,62(sp)
    voltage = (voltage - 600) / 25;
800055d2:	03e15783          	lhu	a5,62(sp)
800055d6:	da878793          	addi	a5,a5,-600
800055da:	51eb8737          	lui	a4,0x51eb8
800055de:	51f70713          	addi	a4,a4,1311 # 51eb851f <_extram_size+0x4feb851f>
800055e2:	02e79733          	mulh	a4,a5,a4
800055e6:	870d                	srai	a4,a4,0x3
800055e8:	87fd                	srai	a5,a5,0x1f
800055ea:	40f707b3          	sub	a5,a4,a5
800055ee:	02f11f23          	sh	a5,62(sp)
    ptr->DCDC_ADVPARAM = (ptr->DCDC_ADVPARAM & ~PCFG_DCDC_ADVPARAM_MIN_DUT_MASK) | PCFG_DCDC_ADVPARAM_MIN_DUT_SET(pcfc_dcdc_min_duty_cycle[voltage]);
800055f2:	47b2                	lw	a5,12(sp)
800055f4:	53d8                	lw	a4,36(a5)
800055f6:	77e1                	lui	a5,0xffff8
800055f8:	0ff78793          	addi	a5,a5,255 # ffff80ff <__AHB_SRAM_segment_end__+0xfdf00ff>
800055fc:	8f7d                	and	a4,a4,a5
800055fe:	03e15783          	lhu	a5,62(sp)
80005602:	04078793          	addi	a5,a5,64
80005606:	978a                	add	a5,a5,sp
80005608:	fdc7c783          	lbu	a5,-36(a5)
8000560c:	00879693          	slli	a3,a5,0x8
80005610:	67a1                	lui	a5,0x8
80005612:	f0078793          	addi	a5,a5,-256 # 7f00 <__FLASH_segment_used_size__+0x8c4>
80005616:	8ff5                	and	a5,a5,a3
80005618:	8f5d                	or	a4,a4,a5
8000561a:	47b2                	lw	a5,12(sp)
8000561c:	d3d8                	sw	a4,36(a5)
}
8000561e:	0001                	nop
80005620:	6121                	addi	sp,sp,64
80005622:	8082                	ret

Disassembly of section .text.qeiv2_config_phmax_phparam:

80005624 <qeiv2_config_phmax_phparam>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] phmax maximum phcnt number, phcnt will rollover to 0 when it upcount to (phmax-1)
 */
static inline void qeiv2_config_phmax_phparam(QEIV2_Type *qeiv2_x, uint32_t phmax)
{
80005624:	1101                	addi	sp,sp,-32
80005626:	c62a                	sw	a0,12(sp)
80005628:	c42e                	sw	a1,8(sp)
    uint32_t tmp;

    if (phmax > 0u) {
8000562a:	47a2                	lw	a5,8(sp)
8000562c:	c781                	beqz	a5,80005634 <.L3>
        phmax--;
8000562e:	47a2                	lw	a5,8(sp)
80005630:	17fd                	addi	a5,a5,-1
80005632:	c43e                	sw	a5,8(sp)

80005634 <.L3>:
    }
    qeiv2_x->PHCFG = QEIV2_PHCFG_PHMAX_SET(phmax);
80005634:	47b2                	lw	a5,12(sp)
80005636:	4722                	lw	a4,8(sp)
80005638:	c3d8                	sw	a4,4(a5)
    if (phmax == 0u) {
8000563a:	47a2                	lw	a5,8(sp)
8000563c:	e791                	bnez	a5,80005648 <.L4>
        qeiv2_x->PHASE_PARAM = 0xFFFFFFFFu;
8000563e:	47b2                	lw	a5,12(sp)
80005640:	577d                	li	a4,-1
80005642:	22e7a823          	sw	a4,560(a5)
    } else {
        tmp = (0x80000000u / (phmax + 1u));
        tmp <<= 1u;
        qeiv2_x->PHASE_PARAM = QEIV2_PHASE_PARAM_PHASE_PARAM_SET(tmp);
    }
}
80005646:	a839                	j	80005664 <.L6>

80005648 <.L4>:
        tmp = (0x80000000u / (phmax + 1u));
80005648:	47a2                	lw	a5,8(sp)
8000564a:	0785                	addi	a5,a5,1
8000564c:	80000737          	lui	a4,0x80000
80005650:	02f757b3          	divu	a5,a4,a5
80005654:	ce3e                	sw	a5,28(sp)
        tmp <<= 1u;
80005656:	47f2                	lw	a5,28(sp)
80005658:	0786                	slli	a5,a5,0x1
8000565a:	ce3e                	sw	a5,28(sp)
        qeiv2_x->PHASE_PARAM = QEIV2_PHASE_PARAM_PHASE_PARAM_SET(tmp);
8000565c:	47b2                	lw	a5,12(sp)
8000565e:	4772                	lw	a4,28(sp)
80005660:	22e7a823          	sw	a4,560(a5)

80005664 <.L6>:
}
80005664:	0001                	nop
80005666:	6105                	addi	sp,sp,32
80005668:	8082                	ret

Disassembly of section .text.qeiv2_reset_counter:

8000566a <qeiv2_reset_counter>:
 * @brief reset zcnt, spdcnt and tmrcnt to 0, reset phcnt to phidx.
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 */
static inline void qeiv2_reset_counter(QEIV2_Type *qeiv2_x)
{
8000566a:	1141                	addi	sp,sp,-16
8000566c:	c62a                	sw	a0,12(sp)
    qeiv2_x->CR |= QEIV2_CR_RSTCNT_MASK;
8000566e:	47b2                	lw	a5,12(sp)
80005670:	439c                	lw	a5,0(a5)
80005672:	0107e713          	ori	a4,a5,16
80005676:	47b2                	lw	a5,12(sp)
80005678:	c398                	sw	a4,0(a5)
}
8000567a:	0001                	nop
8000567c:	0141                	addi	sp,sp,16
8000567e:	8082                	ret

Disassembly of section .text.qeiv2_release_counter:

80005680 <qeiv2_release_counter>:
 * @brief release counter.
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 */
static inline void qeiv2_release_counter(QEIV2_Type *qeiv2_x)
{
80005680:	1141                	addi	sp,sp,-16
80005682:	c62a                	sw	a0,12(sp)
    qeiv2_x->CR &= ~QEIV2_CR_RSTCNT_MASK;
80005684:	47b2                	lw	a5,12(sp)
80005686:	439c                	lw	a5,0(a5)
80005688:	fef7f713          	andi	a4,a5,-17
8000568c:	47b2                	lw	a5,12(sp)
8000568e:	c398                	sw	a4,0(a5)
}
80005690:	0001                	nop
80005692:	0141                	addi	sp,sp,16
80005694:	8082                	ret

Disassembly of section .text.qeiv2_select_spd_tmr_register_content:

80005696 <qeiv2_select_spd_tmr_register_content>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] content @ref qeiv2_spd_tmr_content_t
 */
static inline void qeiv2_select_spd_tmr_register_content(QEIV2_Type *qeiv2_x, qeiv2_spd_tmr_content_t content)
{
80005696:	1141                	addi	sp,sp,-16
80005698:	c62a                	sw	a0,12(sp)
8000569a:	87ae                	mv	a5,a1
8000569c:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_RD_SEL_MASK) | QEIV2_CR_RD_SEL_SET(content);
800056a0:	47b2                	lw	a5,12(sp)
800056a2:	439c                	lw	a5,0(a5)
800056a4:	ff77f713          	andi	a4,a5,-9
800056a8:	00b14783          	lbu	a5,11(sp)
800056ac:	078e                	slli	a5,a5,0x3
800056ae:	8ba1                	andi	a5,a5,8
800056b0:	8f5d                	or	a4,a4,a5
800056b2:	47b2                	lw	a5,12(sp)
800056b4:	c398                	sw	a4,0(a5)
}
800056b6:	0001                	nop
800056b8:	0141                	addi	sp,sp,16
800056ba:	8082                	ret

Disassembly of section .text.qeiv2_config_mode:

800056bc <qeiv2_config_mode>:
#include "hpm_qeiv2_drv.h"
#include "hpm_enc_pos_drv.h"
#include <assert.h>

void qeiv2_config_mode(QEIV2_Type *qeiv2_x, qeiv2_mode_config_t *config)
{
800056bc:	1101                	addi	sp,sp,-32
800056be:	ce06                	sw	ra,28(sp)
800056c0:	c62a                	sw	a0,12(sp)
800056c2:	c42e                	sw	a1,8(sp)
    qeiv2_reset_counter(qeiv2_x);
800056c4:	4532                	lw	a0,12(sp)
800056c6:	3755                	jal	8000566a <qeiv2_reset_counter>
    qeiv2_set_work_mode(qeiv2_x, config->work_mode);
800056c8:	47a2                	lw	a5,8(sp)
800056ca:	0007c783          	lbu	a5,0(a5)
800056ce:	85be                	mv	a1,a5
800056d0:	4532                	lw	a0,12(sp)
800056d2:	7a8030ef          	jal	80008e7a <qeiv2_set_work_mode>
    qeiv2_select_spd_tmr_register_content(qeiv2_x, config->spd_tmr_content_sel);
800056d6:	47a2                	lw	a5,8(sp)
800056d8:	0017c783          	lbu	a5,1(a5)
800056dc:	85be                	mv	a1,a5
800056de:	4532                	lw	a0,12(sp)
800056e0:	3f5d                	jal	80005696 <qeiv2_select_spd_tmr_register_content>
    qeiv2_config_z_phase_counter_mode(qeiv2_x, config->z_count_inc_mode);
800056e2:	47a2                	lw	a5,8(sp)
800056e4:	0027c783          	lbu	a5,2(a5)
800056e8:	85be                	mv	a1,a5
800056ea:	4532                	lw	a0,12(sp)
800056ec:	6f6030ef          	jal	80008de2 <qeiv2_config_z_phase_counter_mode>
    qeiv2_config_phmax_phparam(qeiv2_x, config->phcnt_max);
800056f0:	47a2                	lw	a5,8(sp)
800056f2:	43dc                	lw	a5,4(a5)
800056f4:	85be                	mv	a1,a5
800056f6:	4532                	lw	a0,12(sp)
800056f8:	3735                	jal	80005624 <qeiv2_config_phmax_phparam>
    qeiv2_config_z_phase_calibration(qeiv2_x, config->phcnt_idx, config->z_cali_enable, config->z_cali_ignore_ab);
800056fa:	47a2                	lw	a5,8(sp)
800056fc:	47d8                	lw	a4,12(a5)
800056fe:	47a2                	lw	a5,8(sp)
80005700:	0087c603          	lbu	a2,8(a5)
80005704:	47a2                	lw	a5,8(sp)
80005706:	0097c783          	lbu	a5,9(a5)
8000570a:	86be                	mv	a3,a5
8000570c:	85ba                	mv	a1,a4
8000570e:	4532                	lw	a0,12(sp)
80005710:	702030ef          	jal	80008e12 <qeiv2_config_z_phase_calibration>
    if (config->work_mode == qeiv2_work_mode_abz) {
80005714:	47a2                	lw	a5,8(sp)
80005716:	0007c783          	lbu	a5,0(a5)
8000571a:	eb91                	bnez	a5,8000572e <.L33>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, false, true, true);
8000571c:	4785                	li	a5,1
8000571e:	4705                	li	a4,1
80005720:	4681                	li	a3,0
80005722:	4605                	li	a2,1
80005724:	4585                	li	a1,1
80005726:	4532                	lw	a0,12(sp)
80005728:	776030ef          	jal	80008e9e <qeiv2_config_abz_uvw_signal_edge>
8000572c:	a8a9                	j	80005786 <.L34>

8000572e <.L33>:
    } else if (config->work_mode == qeiv2_work_mode_pd) {
8000572e:	47a2                	lw	a5,8(sp)
80005730:	0007c703          	lbu	a4,0(a5)
80005734:	4785                	li	a5,1
80005736:	00f71b63          	bne	a4,a5,8000574c <.L35>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, false, false, true, true);
8000573a:	4785                	li	a5,1
8000573c:	4705                	li	a4,1
8000573e:	4681                	li	a3,0
80005740:	4601                	li	a2,0
80005742:	4585                	li	a1,1
80005744:	4532                	lw	a0,12(sp)
80005746:	758030ef          	jal	80008e9e <qeiv2_config_abz_uvw_signal_edge>
8000574a:	a835                	j	80005786 <.L34>

8000574c <.L35>:
    } else if (config->work_mode == qeiv2_work_mode_ud) {
8000574c:	47a2                	lw	a5,8(sp)
8000574e:	0007c703          	lbu	a4,0(a5)
80005752:	4789                	li	a5,2
80005754:	00f71b63          	bne	a4,a5,8000576a <.L36>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, false, true, true);
80005758:	4785                	li	a5,1
8000575a:	4705                	li	a4,1
8000575c:	4681                	li	a3,0
8000575e:	4605                	li	a2,1
80005760:	4585                	li	a1,1
80005762:	4532                	lw	a0,12(sp)
80005764:	73a030ef          	jal	80008e9e <qeiv2_config_abz_uvw_signal_edge>
80005768:	a839                	j	80005786 <.L34>

8000576a <.L36>:
    } else if (config->work_mode == qeiv2_work_mode_uvw) {
8000576a:	47a2                	lw	a5,8(sp)
8000576c:	0007c703          	lbu	a4,0(a5)
80005770:	478d                	li	a5,3
80005772:	00f71a63          	bne	a4,a5,80005786 <.L34>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, true, true, true);
80005776:	4785                	li	a5,1
80005778:	4705                	li	a4,1
8000577a:	4685                	li	a3,1
8000577c:	4605                	li	a2,1
8000577e:	4585                	li	a1,1
80005780:	4532                	lw	a0,12(sp)
80005782:	71c030ef          	jal	80008e9e <qeiv2_config_abz_uvw_signal_edge>

80005786 <.L34>:
    } else {
        ;
    }
    qeiv2_release_counter(qeiv2_x);
80005786:	4532                	lw	a0,12(sp)
80005788:	3de5                	jal	80005680 <qeiv2_release_counter>
}
8000578a:	0001                	nop
8000578c:	40f2                	lw	ra,28(sp)
8000578e:	6105                	addi	sp,sp,32
80005790:	8082                	ret

Disassembly of section .text.qeiv2_config_filter:

80005792 <qeiv2_config_filter>:

    return status_success;
}

void qeiv2_config_filter(QEIV2_Type *qeiv2_x, qeiv2_filter_phase_t phase, bool outinv, qeiv2_filter_mode_t mode, bool sync, uint32_t filtlen)
{
80005792:	1101                	addi	sp,sp,-32
80005794:	c62a                	sw	a0,12(sp)
80005796:	c23e                	sw	a5,4(sp)
80005798:	87ae                	mv	a5,a1
8000579a:	00f105a3          	sb	a5,11(sp)
8000579e:	87b2                	mv	a5,a2
800057a0:	00f10523          	sb	a5,10(sp)
800057a4:	87b6                	mv	a5,a3
800057a6:	00f104a3          	sb	a5,9(sp)
800057aa:	87ba                	mv	a5,a4
800057ac:	00f10423          	sb	a5,8(sp)
    uint32_t len = filtlen;
800057b0:	4792                	lw	a5,4(sp)
800057b2:	ce3e                	sw	a5,28(sp)
    uint8_t shift;
    for (shift = 0; shift <= 7u; shift++) {
800057b4:	00010da3          	sb	zero,27(sp)
800057b8:	a00d                	j	800057da <.L81>

800057ba <.L85>:
        if (shift > 0) {
800057ba:	01b14783          	lbu	a5,27(sp)
800057be:	c781                	beqz	a5,800057c6 <.L82>
            len >>= 1u;
800057c0:	47f2                	lw	a5,28(sp)
800057c2:	8385                	srli	a5,a5,0x1
800057c4:	ce3e                	sw	a5,28(sp)

800057c6 <.L82>:
        }
        if (len <= 0x1FFu) {
800057c6:	4772                	lw	a4,28(sp)
800057c8:	1ff00793          	li	a5,511
800057cc:	00e7fd63          	bgeu	a5,a4,800057e6 <.L87>
    for (shift = 0; shift <= 7u; shift++) {
800057d0:	01b14783          	lbu	a5,27(sp)
800057d4:	0785                	addi	a5,a5,1
800057d6:	00f10da3          	sb	a5,27(sp)

800057da <.L81>:
800057da:	01b14703          	lbu	a4,27(sp)
800057de:	479d                	li	a5,7
800057e0:	fce7fde3          	bgeu	a5,a4,800057ba <.L85>
800057e4:	a011                	j	800057e8 <.L84>

800057e6 <.L87>:
            break;
800057e6:	0001                	nop

800057e8 <.L84>:
        }
    }
    if (len > 0x1FFu) {
800057e8:	4772                	lw	a4,28(sp)
800057ea:	1ff00793          	li	a5,511
800057ee:	00e7f863          	bgeu	a5,a4,800057fe <.L86>
        len = 0x1FFu;
800057f2:	1ff00793          	li	a5,511
800057f6:	ce3e                	sw	a5,28(sp)
        shift = 7u;
800057f8:	479d                	li	a5,7
800057fa:	00f10da3          	sb	a5,27(sp)

800057fe <.L86>:
    }

    qeiv2_x->FILT_CFG[phase] =
        QEIV2_FILT_CFG_OUTINV_SET(outinv) | QEIV2_FILT_CFG_MODE_SET(mode) | QEIV2_FILT_CFG_SYNCEN_SET(sync) | QEIV2_FILT_CFG_FILTLEN_SET(((shift << 9u) | len));
800057fe:	00a14783          	lbu	a5,10(sp)
80005802:	01079713          	slli	a4,a5,0x10
80005806:	67c1                	lui	a5,0x10
80005808:	8f7d                	and	a4,a4,a5
8000580a:	00914783          	lbu	a5,9(sp)
8000580e:	07b6                	slli	a5,a5,0xd
80005810:	0807c7b3          	zext.h	a5,a5
80005814:	8f5d                	or	a4,a4,a5
80005816:	00814783          	lbu	a5,8(sp)
8000581a:	00c79693          	slli	a3,a5,0xc
8000581e:	6785                	lui	a5,0x1
80005820:	8ff5                	and	a5,a5,a3
80005822:	00f766b3          	or	a3,a4,a5
80005826:	01b14783          	lbu	a5,27(sp)
8000582a:	00979713          	slli	a4,a5,0x9
8000582e:	47f2                	lw	a5,28(sp)
80005830:	8f5d                	or	a4,a4,a5
80005832:	6785                	lui	a5,0x1
80005834:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80005836:	8f7d                	and	a4,a4,a5
    qeiv2_x->FILT_CFG[phase] =
80005838:	00b14783          	lbu	a5,11(sp)
        QEIV2_FILT_CFG_OUTINV_SET(outinv) | QEIV2_FILT_CFG_MODE_SET(mode) | QEIV2_FILT_CFG_SYNCEN_SET(sync) | QEIV2_FILT_CFG_FILTLEN_SET(((shift << 9u) | len));
8000583c:	8f55                	or	a4,a4,a3
    qeiv2_x->FILT_CFG[phase] =
8000583e:	46b2                	lw	a3,12(sp)
80005840:	02478793          	addi	a5,a5,36
80005844:	078a                	slli	a5,a5,0x2
80005846:	97b6                	add	a5,a5,a3
80005848:	c398                	sw	a4,0(a5)
}
8000584a:	0001                	nop
8000584c:	6105                	addi	sp,sp,32
8000584e:	8082                	ret

Disassembly of section .text.hpm_mcl_abz_get_theta:

80005850 <hpm_mcl_abz_get_theta>:
#ifdef HPMSOC_HAS_HPMSDK_QEIV2
#include "hpm_qeiv2_drv.h"
#endif

hpm_mcl_stat_t hpm_mcl_abz_get_theta(void *qei_base, uint32_t phase_count, float deta_theta, float *theta)
{
80005850:	7179                	addi	sp,sp,-48
80005852:	d606                	sw	ra,44(sp)
80005854:	c62a                	sw	a0,12(sp)
80005856:	c42e                	sw	a1,8(sp)
80005858:	e22a                	fsw	fa0,4(sp)
8000585a:	c032                	sw	a2,0(sp)
    uint32_t  pos;
    float angle = 0.0;
8000585c:	ce02                	sw	zero,28(sp)

    MCL_ASSERT_OPT(theta != NULL, mcl_invalid_pointer);
8000585e:	4782                	lw	a5,0(sp)
80005860:	eb91                	bnez	a5,80005874 <.L6>
80005862:	46d1                	li	a3,20
80005864:	a8018613          	addi	a2,gp,-1408 # 80003318 <.LC0>
80005868:	458d                	li	a1,3
8000586a:	acc18513          	addi	a0,gp,-1332 # 80003364 <.LC1>
8000586e:	2f3d                	jal	80005fac <printf>
80005870:	478d                	li	a5,3
80005872:	a02d                	j	8000589c <.L7>

80005874 <.L6>:
#ifdef HPMSOC_HAS_HPMSDK_QEI
    pos = qei_get_current_phase_phcnt((QEI_Type *)qei_base);
#endif
#ifdef HPMSOC_HAS_HPMSDK_QEIV2
    pos = qeiv2_get_current_phase_phcnt((QEIV2_Type *)qei_base);
80005874:	4532                	lw	a0,12(sp)
80005876:	7dc030ef          	jal	80009052 <qeiv2_get_current_phase_phcnt>
8000587a:	cc2a                	sw	a0,24(sp)
#endif
    angle = pos % phase_count;
8000587c:	4762                	lw	a4,24(sp)
8000587e:	47a2                	lw	a5,8(sp)
80005880:	02f777b3          	remu	a5,a4,a5
80005884:	d017f7d3          	fcvt.s.wu	fa5,a5
80005888:	ee3e                	fsw	fa5,28(sp)
    angle *= deta_theta;
8000588a:	6772                	flw	fa4,28(sp)
8000588c:	6792                	flw	fa5,4(sp)
8000588e:	10f777d3          	fmul.s	fa5,fa4,fa5
80005892:	ee3e                	fsw	fa5,28(sp)
    *theta = angle;
80005894:	4782                	lw	a5,0(sp)
80005896:	67f2                	flw	fa5,28(sp)
80005898:	e39c                	fsw	fa5,0(a5)

    return mcl_success;
8000589a:	4781                	li	a5,0

8000589c <.L7>:
}
8000589c:	853e                	mv	a0,a5
8000589e:	50b2                	lw	ra,44(sp)
800058a0:	6145                	addi	sp,sp,48
800058a2:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_xtoa:

800058a4 <__SEGGER_RTL_xtoa>:
800058a4:	882e                	mv	a6,a1
800058a6:	ca91                	beqz	a3,800058ba <__SEGGER_RTL_xtoa+0x16>
800058a8:	00180693          	addi	a3,a6,1
800058ac:	02d00593          	li	a1,45
800058b0:	00b80023          	sb	a1,0(a6)
800058b4:	40a00533          	neg	a0,a0
800058b8:	a011                	j	800058bc <__SEGGER_RTL_xtoa+0x18>
800058ba:	86c2                	mv	a3,a6
800058bc:	ffe68713          	addi	a4,a3,-2 # f3fffffe <__AHB_SRAM_segment_end__+0x3df7ffe>
800058c0:	48a5                	li	a7,9
800058c2:	85aa                	mv	a1,a0
800058c4:	02c55533          	divu	a0,a0,a2
800058c8:	02c507b3          	mul	a5,a0,a2
800058cc:	40f587b3          	sub	a5,a1,a5
800058d0:	00f8e563          	bltu	a7,a5,800058da <__SEGGER_RTL_xtoa+0x36>
800058d4:	03078793          	addi	a5,a5,48
800058d8:	a019                	j	800058de <__SEGGER_RTL_xtoa+0x3a>
800058da:	05778793          	addi	a5,a5,87
800058de:	00f70123          	sb	a5,2(a4) # 80000002 <_extram_size+0x7e000002>
800058e2:	0705                	addi	a4,a4,1
800058e4:	fcc5ffe3          	bgeu	a1,a2,800058c2 <__SEGGER_RTL_xtoa+0x1e>
800058e8:	00070123          	sb	zero,2(a4)
800058ec:	0006c503          	lbu	a0,0(a3)
800058f0:	85ba                	mv	a1,a4
800058f2:	00174603          	lbu	a2,1(a4)
800058f6:	00a700a3          	sb	a0,1(a4)
800058fa:	00168513          	addi	a0,a3,1
800058fe:	00c68023          	sb	a2,0(a3)
80005902:	177d                	addi	a4,a4,-1
80005904:	86aa                	mv	a3,a0
80005906:	feb563e3          	bltu	a0,a1,800058ec <__SEGGER_RTL_xtoa+0x48>
8000590a:	8542                	mv	a0,a6
8000590c:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_X_assert:

8000590e <__SEGGER_RTL_X_assert>:
8000590e:	1101                	addi	sp,sp,-32
80005910:	ce06                	sw	ra,28(sp)
80005912:	cc22                	sw	s0,24(sp)
80005914:	ca26                	sw	s1,20(sp)
80005916:	86b2                	mv	a3,a2
80005918:	842e                	mv	s0,a1
8000591a:	84aa                	mv	s1,a0
8000591c:	004c                	addi	a1,sp,4
8000591e:	4629                	li	a2,10
80005920:	8536                	mv	a0,a3
80005922:	7a2030ef          	jal	800090c4 <itoa>
80005926:	8522                	mv	a0,s0
80005928:	02b030ef          	jal	80009152 <__SEGGER_RTL_puts_no_nl>
8000592c:	8000a537          	lui	a0,0x8000a
80005930:	e4b50513          	addi	a0,a0,-437 # 80009e4b <.L.str>
80005934:	01f030ef          	jal	80009152 <__SEGGER_RTL_puts_no_nl>
80005938:	0048                	addi	a0,sp,4
8000593a:	019030ef          	jal	80009152 <__SEGGER_RTL_puts_no_nl>
8000593e:	0f718513          	addi	a0,gp,247 # 8000398f <.L.str.1>
80005942:	011030ef          	jal	80009152 <__SEGGER_RTL_puts_no_nl>
80005946:	8526                	mv	a0,s1
80005948:	00b030ef          	jal	80009152 <__SEGGER_RTL_puts_no_nl>
8000594c:	8000a537          	lui	a0,0x8000a
80005950:	e4d50513          	addi	a0,a0,-435 # 80009e4d <.L.str.2>
80005954:	7fe030ef          	jal	80009152 <__SEGGER_RTL_puts_no_nl>
80005958:	798030ef          	jal	800090f0 <abort>

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_DFL:

8000595c <__SEGGER_RTL_SIGNAL_SIG_DFL>:
8000595c:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_ERR:

8000595e <__SEGGER_RTL_SIGNAL_SIG_ERR>:
8000595e:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_IGN:

80005960 <__SEGGER_RTL_SIGNAL_SIG_IGN>:
80005960:	8082                	ret

Disassembly of section .text.libc.__floatundisf:

80005962 <__floatundisf>:
80005962:	e581                	bnez	a1,8000596a <.L__floatundisf_big>
80005964:	d0157553          	fcvt.s.wu	fa0,a0
80005968:	8082                	ret

8000596a <.L__floatundisf_big>:
8000596a:	c9ad                	beqz	a1,800059dc <.L__floatundisf_high_word_zero>
8000596c:	4701                	li	a4,0
8000596e:	0105d693          	srli	a3,a1,0x10
80005972:	e299                	bnez	a3,80005978 <.Ltmp30>
80005974:	0741                	addi	a4,a4,16
80005976:	05c2                	slli	a1,a1,0x10

80005978 <.Ltmp30>:
80005978:	0185d693          	srli	a3,a1,0x18
8000597c:	e299                	bnez	a3,80005982 <.Ltmp31>
8000597e:	0721                	addi	a4,a4,8
80005980:	05a2                	slli	a1,a1,0x8

80005982 <.Ltmp31>:
80005982:	01c5d693          	srli	a3,a1,0x1c
80005986:	e299                	bnez	a3,8000598c <.Ltmp32>
80005988:	0711                	addi	a4,a4,4
8000598a:	0592                	slli	a1,a1,0x4

8000598c <.Ltmp32>:
8000598c:	01e5d693          	srli	a3,a1,0x1e
80005990:	e299                	bnez	a3,80005996 <.Ltmp33>
80005992:	0709                	addi	a4,a4,2
80005994:	058a                	slli	a1,a1,0x2

80005996 <.Ltmp33>:
80005996:	0005c463          	bltz	a1,8000599e <.Ltmp34>
8000599a:	0705                	addi	a4,a4,1
8000599c:	0586                	slli	a1,a1,0x1

8000599e <.Ltmp34>:
8000599e:	fff74613          	not	a2,a4
800059a2:	00c556b3          	srl	a3,a0,a2
800059a6:	8285                	srli	a3,a3,0x1
800059a8:	8dd5                	or	a1,a1,a3
800059aa:	00e51533          	sll	a0,a0,a4
800059ae:	0be60613          	addi	a2,a2,190
800059b2:	00a03533          	snez	a0,a0
800059b6:	8dc9                	or	a1,a1,a0

800059b8 <.L__floatundisf_round_and_pack>:
800059b8:	065e                	slli	a2,a2,0x17
800059ba:	0085d513          	srli	a0,a1,0x8
800059be:	05de                	slli	a1,a1,0x17
800059c0:	0005a333          	sltz	t1,a1
800059c4:	95ae                	add	a1,a1,a1
800059c6:	959a                	add	a1,a1,t1
800059c8:	0005d663          	bgez	a1,800059d4 <.L__floatundisf_round_down>
800059cc:	95ae                	add	a1,a1,a1
800059ce:	00b035b3          	snez	a1,a1
800059d2:	952e                	add	a0,a0,a1

800059d4 <.L__floatundisf_round_down>:
800059d4:	9532                	add	a0,a0,a2

800059d6 <.L__floatundisf_done>:
800059d6:	f0050553          	fmv.w.x	fa0,a0
800059da:	8082                	ret

800059dc <.L__floatundisf_high_word_zero>:
800059dc:	dd6d                	beqz	a0,800059d6 <.L__floatundisf_done>
800059de:	09d00613          	li	a2,157
800059e2:	01055693          	srli	a3,a0,0x10
800059e6:	e299                	bnez	a3,800059ec <.Ltmp35>
800059e8:	0542                	slli	a0,a0,0x10
800059ea:	1641                	addi	a2,a2,-16

800059ec <.Ltmp35>:
800059ec:	01855693          	srli	a3,a0,0x18
800059f0:	e299                	bnez	a3,800059f6 <.Ltmp36>
800059f2:	0522                	slli	a0,a0,0x8
800059f4:	1661                	addi	a2,a2,-8

800059f6 <.Ltmp36>:
800059f6:	01c55693          	srli	a3,a0,0x1c
800059fa:	e299                	bnez	a3,80005a00 <.Ltmp37>
800059fc:	0512                	slli	a0,a0,0x4
800059fe:	1671                	addi	a2,a2,-4

80005a00 <.Ltmp37>:
80005a00:	01e55693          	srli	a3,a0,0x1e
80005a04:	e299                	bnez	a3,80005a0a <.Ltmp38>
80005a06:	050a                	slli	a0,a0,0x2
80005a08:	1679                	addi	a2,a2,-2

80005a0a <.Ltmp38>:
80005a0a:	00054463          	bltz	a0,80005a12 <.Ltmp39>
80005a0e:	0506                	slli	a0,a0,0x1
80005a10:	167d                	addi	a2,a2,-1

80005a12 <.Ltmp39>:
80005a12:	85aa                	mv	a1,a0
80005a14:	4501                	li	a0,0
80005a16:	b74d                	j	800059b8 <.L__floatundisf_round_and_pack>

Disassembly of section .text.libc.__extendsfdf2:

80005a18 <__extendsfdf2>:
80005a18:	e0050553          	fmv.x.w	a0,fa0
80005a1c:	00151293          	slli	t0,a0,0x1
80005a20:	010006b7          	lui	a3,0x1000
80005a24:	02d2ea63          	bltu	t0,a3,80005a58 <.L__extendsfdf2_subnormal>
80005a28:	0042d593          	srli	a1,t0,0x4
80005a2c:	38000637          	lui	a2,0x38000
80005a30:	95b2                	add	a1,a1,a2
80005a32:	01f55693          	srli	a3,a0,0x1f
80005a36:	06fe                	slli	a3,a3,0x1f
80005a38:	8dd5                	or	a1,a1,a3
80005a3a:	0576                	slli	a0,a0,0x1d
80005a3c:	ff0006b7          	lui	a3,0xff000
80005a40:	00d2f363          	bgeu	t0,a3,80005a46 <.L__extendsfdf2_inf_nan>
80005a44:	8082                	ret

80005a46 <.L__extendsfdf2_inf_nan>:
80005a46:	38000637          	lui	a2,0x38000
80005a4a:	95b2                	add	a1,a1,a2
80005a4c:	00d28563          	beq	t0,a3,80005a56 <.L__extendsfdf2_ret>
80005a50:	00080637          	lui	a2,0x80
80005a54:	8dd1                	or	a1,a1,a2

80005a56 <.L__extendsfdf2_ret>:
80005a56:	8082                	ret

80005a58 <.L__extendsfdf2_subnormal>:
80005a58:	01f55593          	srli	a1,a0,0x1f
80005a5c:	05fe                	slli	a1,a1,0x1f
80005a5e:	4501                	li	a0,0
80005a60:	8082                	ret

Disassembly of section .text.libc.__truncdfsf2:

80005a62 <__truncdfsf2>:
80005a62:	00159693          	slli	a3,a1,0x1
80005a66:	82d5                	srli	a3,a3,0x15
80005a68:	7ff00613          	li	a2,2047
80005a6c:	04c68a63          	beq	a3,a2,80005ac0 <.L__truncdfsf2_inf_nan>
80005a70:	c8068693          	addi	a3,a3,-896 # fefffc80 <__AHB_SRAM_segment_end__+0xedf7c80>
80005a74:	04d05063          	blez	a3,80005ab4 <.L__truncdfsf2_underflow>
80005a78:	0ff00613          	li	a2,255
80005a7c:	04c6f663          	bgeu	a3,a2,80005ac8 <.L__truncdfsf2_inf>
80005a80:	06de                	slli	a3,a3,0x17
80005a82:	01f5d613          	srli	a2,a1,0x1f
80005a86:	067e                	slli	a2,a2,0x1f
80005a88:	8ed1                	or	a3,a3,a2
80005a8a:	05b2                	slli	a1,a1,0xc
80005a8c:	01455613          	srli	a2,a0,0x14
80005a90:	8dd1                	or	a1,a1,a2
80005a92:	81a5                	srli	a1,a1,0x9
80005a94:	00251613          	slli	a2,a0,0x2
80005a98:	00062733          	sltz	a4,a2
80005a9c:	9632                	add	a2,a2,a2
80005a9e:	000627b3          	sltz	a5,a2
80005aa2:	9632                	add	a2,a2,a2
80005aa4:	963a                	add	a2,a2,a4
80005aa6:	c211                	beqz	a2,80005aaa <.L__truncdfsf2_no_round_tie>
80005aa8:	95be                	add	a1,a1,a5

80005aaa <.L__truncdfsf2_no_round_tie>:
80005aaa:	00d58533          	add	a0,a1,a3
80005aae:	f0050553          	fmv.w.x	fa0,a0
80005ab2:	8082                	ret

80005ab4 <.L__truncdfsf2_underflow>:
80005ab4:	01f5d513          	srli	a0,a1,0x1f
80005ab8:	057e                	slli	a0,a0,0x1f
80005aba:	f0050553          	fmv.w.x	fa0,a0
80005abe:	8082                	ret

80005ac0 <.L__truncdfsf2_inf_nan>:
80005ac0:	00c59693          	slli	a3,a1,0xc
80005ac4:	8ec9                	or	a3,a3,a0
80005ac6:	ea91                	bnez	a3,80005ada <.L__truncdfsf2_nan>

80005ac8 <.L__truncdfsf2_inf>:
80005ac8:	81fd                	srli	a1,a1,0x1f
80005aca:	05fe                	slli	a1,a1,0x1f
80005acc:	7f800537          	lui	a0,0x7f800
80005ad0:	8d4d                	or	a0,a0,a1
80005ad2:	4581                	li	a1,0
80005ad4:	f0050553          	fmv.w.x	fa0,a0
80005ad8:	8082                	ret

80005ada <.L__truncdfsf2_nan>:
80005ada:	800006b7          	lui	a3,0x80000
80005ade:	00d5f633          	and	a2,a1,a3
80005ae2:	058e                	slli	a1,a1,0x3
80005ae4:	8175                	srli	a0,a0,0x1d
80005ae6:	8d4d                	or	a0,a0,a1
80005ae8:	0506                	slli	a0,a0,0x1
80005aea:	8105                	srli	a0,a0,0x1
80005aec:	8d51                	or	a0,a0,a2
80005aee:	82a5                	srli	a3,a3,0x9
80005af0:	8d55                	or	a0,a0,a3
80005af2:	f0050553          	fmv.w.x	fa0,a0
80005af6:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isnan:

80005af8 <__SEGGER_RTL_float32_isnan>:
80005af8:	e0051553          	fclass.s	a0,fa0
80005afc:	30057513          	andi	a0,a0,768
80005b00:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isinf:

80005b02 <__SEGGER_RTL_float32_isinf>:
80005b02:	e0051553          	fclass.s	a0,fa0
80005b06:	08157513          	andi	a0,a0,129
80005b0a:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isnormal:

80005b0c <__SEGGER_RTL_float32_isnormal>:
80005b0c:	e0051553          	fclass.s	a0,fa0
80005b10:	04257513          	andi	a0,a0,66
80005b14:	8082                	ret

Disassembly of section .text.libc.frexpf:

80005b16 <frexpf>:
80005b16:	e00505d3          	fmv.x.w	a1,fa0
80005b1a:	0175d613          	srli	a2,a1,0x17
80005b1e:	0ff67613          	zext.b	a2,a2
80005b22:	0ff00693          	li	a3,255
80005b26:	00d60363          	beq	a2,a3,80005b2c <frexpf+0x16>
80005b2a:	e601                	bnez	a2,80005b32 <frexpf+0x1c>
80005b2c:	00052023          	sw	zero,0(a0) # 7f800000 <_extram_size+0x7d800000>
80005b30:	8082                	ret
80005b32:	f8260613          	addi	a2,a2,-126 # 7ff82 <__DLM_segment_size__+0x3ff82>
80005b36:	c110                	sw	a2,0(a0)
80005b38:	80800537          	lui	a0,0x80800
80005b3c:	157d                	addi	a0,a0,-1 # 807fffff <__FLASH_segment_used_end__+0x7f59c3>
80005b3e:	8d6d                	and	a0,a0,a1
80005b40:	3f0005b7          	lui	a1,0x3f000
80005b44:	8d4d                	or	a0,a0,a1
80005b46:	f0050553          	fmv.w.x	fa0,a0
80005b4a:	8082                	ret

Disassembly of section .text.libc.fmodf:

80005b4c <fmodf>:
80005b4c:	e0051553          	fclass.s	a0,fa0
80005b50:	3bf57593          	andi	a1,a0,959
80005b54:	e1e5                	bnez	a1,80005c34 <fmodf+0xe8>
80005b56:	e00595d3          	fclass.s	a1,fa1
80005b5a:	3bf5f593          	andi	a1,a1,959
80005b5e:	e9f9                	bnez	a1,80005c34 <fmodf+0xe8>
80005b60:	e0058653          	fmv.x.w	a2,fa1
80005b64:	e0050753          	fmv.x.w	a4,fa0
80005b68:	80000537          	lui	a0,0x80000
80005b6c:	00171593          	slli	a1,a4,0x1
80005b70:	0015d693          	srli	a3,a1,0x1
80005b74:	00a77833          	and	a6,a4,a0
80005b78:	0cd67963          	bgeu	a2,a3,80005c4a <fmodf+0xfe>
80005b7c:	008007b7          	lui	a5,0x800
80005b80:	81e1                	srli	a1,a1,0x18
80005b82:	fff78513          	addi	a0,a5,-1 # 7fffff <__DLM_segment_end__+0x5bffff>
80005b86:	c589                	beqz	a1,80005b90 <fmodf+0x44>
80005b88:	00a776b3          	and	a3,a4,a0
80005b8c:	8edd                	or	a3,a3,a5
80005b8e:	a831                	j	80005baa <fmodf+0x5e>
80005b90:	0176d593          	srli	a1,a3,0x17
80005b94:	e991                	bnez	a1,80005ba8 <fmodf+0x5c>
80005b96:	8736                	mv	a4,a3
80005b98:	00171693          	slli	a3,a4,0x1
80005b9c:	01675793          	srli	a5,a4,0x16
80005ba0:	15fd                	addi	a1,a1,-1 # 3effffff <_extram_size+0x3cffffff>
80005ba2:	8736                	mv	a4,a3
80005ba4:	dbf5                	beqz	a5,80005b98 <fmodf+0x4c>
80005ba6:	a011                	j	80005baa <fmodf+0x5e>
80005ba8:	4581                	li	a1,0
80005baa:	00161713          	slli	a4,a2,0x1
80005bae:	8361                	srli	a4,a4,0x18
80005bb0:	c711                	beqz	a4,80005bbc <fmodf+0x70>
80005bb2:	8d71                	and	a0,a0,a2
80005bb4:	00800637          	lui	a2,0x800
80005bb8:	8e49                	or	a2,a2,a0
80005bba:	a829                	j	80005bd4 <fmodf+0x88>
80005bbc:	4701                	li	a4,0
80005bbe:	01765513          	srli	a0,a2,0x17
80005bc2:	e909                	bnez	a0,80005bd4 <fmodf+0x88>
80005bc4:	87b2                	mv	a5,a2
80005bc6:	00179613          	slli	a2,a5,0x1
80005bca:	0167d513          	srli	a0,a5,0x16
80005bce:	177d                	addi	a4,a4,-1
80005bd0:	87b2                	mv	a5,a2
80005bd2:	d975                	beqz	a0,80005bc6 <fmodf+0x7a>
80005bd4:	02b75063          	bge	a4,a1,80005bf4 <fmodf+0xa8>
80005bd8:	40c687b3          	sub	a5,a3,a2
80005bdc:	0007c563          	bltz	a5,80005be6 <fmodf+0x9a>
80005be0:	02c68063          	beq	a3,a2,80005c00 <fmodf+0xb4>
80005be4:	a011                	j	80005be8 <fmodf+0x9c>
80005be6:	87b6                	mv	a5,a3
80005be8:	15fd                	addi	a1,a1,-1
80005bea:	00179693          	slli	a3,a5,0x1
80005bee:	feb745e3          	blt	a4,a1,80005bd8 <fmodf+0x8c>
80005bf2:	85ba                	mv	a1,a4
80005bf4:	40c68733          	sub	a4,a3,a2
80005bf8:	00074763          	bltz	a4,80005c06 <fmodf+0xba>
80005bfc:	00c69663          	bne	a3,a2,80005c08 <fmodf+0xbc>
80005c00:	f0080553          	fmv.w.x	fa0,a6
80005c04:	8082                	ret
80005c06:	8736                	mv	a4,a3
80005c08:	01775513          	srli	a0,a4,0x17
80005c0c:	e909                	bnez	a0,80005c1e <fmodf+0xd2>
80005c0e:	00171613          	slli	a2,a4,0x1
80005c12:	01675513          	srli	a0,a4,0x16
80005c16:	15fd                	addi	a1,a1,-1
80005c18:	8732                	mv	a4,a2
80005c1a:	d975                	beqz	a0,80005c0e <fmodf+0xc2>
80005c1c:	a011                	j	80005c20 <fmodf+0xd4>
80005c1e:	863a                	mv	a2,a4
80005c20:	02b05863          	blez	a1,80005c50 <fmodf+0x104>
80005c24:	fff58693          	addi	a3,a1,-1
80005c28:	06de                	slli	a3,a3,0x17
80005c2a:	96c2                	add	a3,a3,a6
80005c2c:	9636                	add	a2,a2,a3
80005c2e:	f0060553          	fmv.w.x	fa0,a2
80005c32:	8082                	ret
80005c34:	30057593          	andi	a1,a0,768
80005c38:	fded                	bnez	a1,80005c32 <fmodf+0xe6>
80005c3a:	e00595d3          	fclass.s	a1,fa1
80005c3e:	3005f613          	andi	a2,a1,768
80005c42:	ce09                	beqz	a2,80005c5c <fmodf+0x110>
80005c44:	20b58553          	fmv.s	fa0,fa1
80005c48:	8082                	ret
80005c4a:	fad60be3          	beq	a2,a3,80005c00 <fmodf+0xb4>
80005c4e:	b7d5                	j	80005c32 <fmodf+0xe6>
80005c50:	4681                	li	a3,0
80005c52:	4505                	li	a0,1
80005c54:	8d0d                	sub	a0,a0,a1
80005c56:	00a65633          	srl	a2,a2,a0
80005c5a:	b7f9                	j	80005c28 <fmodf+0xdc>
80005c5c:	f00007d3          	fmv.w.x	fa5,zero
80005c60:	a0f52653          	feq.s	a2,fa0,fa5
80005c64:	c601                	beqz	a2,80005c6c <fmodf+0x120>
80005c66:	a0f5a653          	feq.s	a2,fa1,fa5
80005c6a:	d661                	beqz	a2,80005c32 <fmodf+0xe6>
80005c6c:	08157513          	andi	a0,a0,129
80005c70:	c511                	beqz	a0,80005c7c <fmodf+0x130>
80005c72:	7fc00537          	lui	a0,0x7fc00
80005c76:	f0050553          	fmv.w.x	fa0,a0
80005c7a:	8082                	ret
80005c7c:	0815f513          	andi	a0,a1,129
80005c80:	f94d                	bnez	a0,80005c32 <fmodf+0xe6>
80005c82:	e0058553          	fmv.x.w	a0,fa1
80005c86:	0506                	slli	a0,a0,0x1
80005c88:	00155613          	srli	a2,a0,0x1
80005c8c:	ec061ce3          	bnez	a2,80005b64 <fmodf+0x18>
80005c90:	b7cd                	j	80005c72 <fmodf+0x126>

Disassembly of section .text.libc.abs:

80005c92 <abs>:
80005c92:	41f55593          	srai	a1,a0,0x1f
80005c96:	8d2d                	xor	a0,a0,a1
80005c98:	8d0d                	sub	a0,a0,a1
80005c9a:	8082                	ret

Disassembly of section .text.libc.memcpy:

80005c9c <memcpy>:
80005c9c:	c251                	beqz	a2,80005d20 <.Lmemcpy_done>
80005c9e:	87aa                	mv	a5,a0
80005ca0:	00b546b3          	xor	a3,a0,a1
80005ca4:	06fa                	slli	a3,a3,0x1e
80005ca6:	e2bd                	bnez	a3,80005d0c <.Lmemcpy_byte_copy>
80005ca8:	01e51693          	slli	a3,a0,0x1e
80005cac:	ce81                	beqz	a3,80005cc4 <.Lmemcpy_aligned>

80005cae <.Lmemcpy_word_align>:
80005cae:	00058683          	lb	a3,0(a1)
80005cb2:	00d50023          	sb	a3,0(a0) # 7fc00000 <_extram_size+0x7dc00000>
80005cb6:	0585                	addi	a1,a1,1
80005cb8:	0505                	addi	a0,a0,1
80005cba:	167d                	addi	a2,a2,-1 # 7fffff <__DLM_segment_end__+0x5bffff>
80005cbc:	c22d                	beqz	a2,80005d1e <.Lmemcpy_memcpy_end>
80005cbe:	01e51693          	slli	a3,a0,0x1e
80005cc2:	f6f5                	bnez	a3,80005cae <.Lmemcpy_word_align>

80005cc4 <.Lmemcpy_aligned>:
80005cc4:	02000693          	li	a3,32
80005cc8:	02d66763          	bltu	a2,a3,80005cf6 <.Lmemcpy_word_copy>

80005ccc <.Lmemcpy_aligned_block_copy_loop>:
80005ccc:	4198                	lw	a4,0(a1)
80005cce:	c118                	sw	a4,0(a0)
80005cd0:	41d8                	lw	a4,4(a1)
80005cd2:	c158                	sw	a4,4(a0)
80005cd4:	4598                	lw	a4,8(a1)
80005cd6:	c518                	sw	a4,8(a0)
80005cd8:	45d8                	lw	a4,12(a1)
80005cda:	c558                	sw	a4,12(a0)
80005cdc:	4998                	lw	a4,16(a1)
80005cde:	c918                	sw	a4,16(a0)
80005ce0:	49d8                	lw	a4,20(a1)
80005ce2:	c958                	sw	a4,20(a0)
80005ce4:	4d98                	lw	a4,24(a1)
80005ce6:	cd18                	sw	a4,24(a0)
80005ce8:	4dd8                	lw	a4,28(a1)
80005cea:	cd58                	sw	a4,28(a0)
80005cec:	9536                	add	a0,a0,a3
80005cee:	95b6                	add	a1,a1,a3
80005cf0:	8e15                	sub	a2,a2,a3
80005cf2:	fcd67de3          	bgeu	a2,a3,80005ccc <.Lmemcpy_aligned_block_copy_loop>

80005cf6 <.Lmemcpy_word_copy>:
80005cf6:	c605                	beqz	a2,80005d1e <.Lmemcpy_memcpy_end>
80005cf8:	4691                	li	a3,4
80005cfa:	00d66963          	bltu	a2,a3,80005d0c <.Lmemcpy_byte_copy>

80005cfe <.Lmemcpy_word_copy_loop>:
80005cfe:	4198                	lw	a4,0(a1)
80005d00:	c118                	sw	a4,0(a0)
80005d02:	9536                	add	a0,a0,a3
80005d04:	95b6                	add	a1,a1,a3
80005d06:	8e15                	sub	a2,a2,a3
80005d08:	fed67be3          	bgeu	a2,a3,80005cfe <.Lmemcpy_word_copy_loop>

80005d0c <.Lmemcpy_byte_copy>:
80005d0c:	ca09                	beqz	a2,80005d1e <.Lmemcpy_memcpy_end>

80005d0e <.Lmemcpy_byte_copy_loop>:
80005d0e:	00058703          	lb	a4,0(a1)
80005d12:	00e50023          	sb	a4,0(a0)
80005d16:	0585                	addi	a1,a1,1
80005d18:	0505                	addi	a0,a0,1
80005d1a:	167d                	addi	a2,a2,-1
80005d1c:	fa6d                	bnez	a2,80005d0e <.Lmemcpy_byte_copy_loop>

80005d1e <.Lmemcpy_memcpy_end>:
80005d1e:	853e                	mv	a0,a5

80005d20 <.Lmemcpy_done>:
80005d20:	8082                	ret

Disassembly of section .text.libc.strnlen:

80005d22 <strnlen>:
80005d22:	cda9                	beqz	a1,80005d7c <strnlen+0x5a>
80005d24:	00054603          	lbu	a2,0(a0)
80005d28:	ca31                	beqz	a2,80005d7c <strnlen+0x5a>
80005d2a:	ffc57713          	andi	a4,a0,-4
80005d2e:	00357613          	andi	a2,a0,3
80005d32:	00351693          	slli	a3,a0,0x3
80005d36:	95b2                	add	a1,a1,a2
80005d38:	4310                	lw	a2,0(a4)
80005d3a:	57fd                	li	a5,-1
80005d3c:	00d796b3          	sll	a3,a5,a3
80005d40:	fff6c693          	not	a3,a3
80005d44:	4791                	li	a5,4
80005d46:	8ed1                	or	a3,a3,a2
80005d48:	02f5ed63          	bltu	a1,a5,80005d82 <strnlen+0x60>
80005d4c:	01010637          	lui	a2,0x1010
80005d50:	808087b7          	lui	a5,0x80808
80005d54:	10060893          	addi	a7,a2,256 # 1010100 <_flash_size+0x10100>
80005d58:	08078793          	addi	a5,a5,128 # 80808080 <__FLASH_segment_used_end__+0x7fda44>
80005d5c:	480d                	li	a6,3
80005d5e:	863a                	mv	a2,a4
80005d60:	40d88733          	sub	a4,a7,a3
80005d64:	8f55                	or	a4,a4,a3
80005d66:	8f7d                	and	a4,a4,a5
80005d68:	00f71c63          	bne	a4,a5,80005d80 <strnlen+0x5e>
80005d6c:	4254                	lw	a3,4(a2)
80005d6e:	00460713          	addi	a4,a2,4
80005d72:	15f1                	addi	a1,a1,-4
80005d74:	863a                	mv	a2,a4
80005d76:	feb865e3          	bltu	a6,a1,80005d60 <strnlen+0x3e>
80005d7a:	a021                	j	80005d82 <strnlen+0x60>
80005d7c:	4501                	li	a0,0
80005d7e:	8082                	ret
80005d80:	8732                	mv	a4,a2
80005d82:	0ff6f613          	zext.b	a2,a3
80005d86:	c215                	beqz	a2,80005daa <strnlen+0x88>
80005d88:	6641                	lui	a2,0x10
80005d8a:	f0060613          	addi	a2,a2,-256 # ff00 <__AHB_SRAM_segment_size__+0x7f00>
80005d8e:	8e75                	and	a2,a2,a3
80005d90:	ce01                	beqz	a2,80005da8 <strnlen+0x86>
80005d92:	00ff0637          	lui	a2,0xff0
80005d96:	8e75                	and	a2,a2,a3
80005d98:	c205                	beqz	a2,80005db8 <strnlen+0x96>
80005d9a:	82e1                	srli	a3,a3,0x18
80005d9c:	00d03633          	snez	a2,a3
80005da0:	060d                	addi	a2,a2,3 # ff0003 <__DLM_segment_end__+0xdb0003>
80005da2:	00b67663          	bgeu	a2,a1,80005dae <strnlen+0x8c>
80005da6:	a029                	j	80005db0 <strnlen+0x8e>
80005da8:	4605                	li	a2,1
80005daa:	00b66363          	bltu	a2,a1,80005db0 <strnlen+0x8e>
80005dae:	862e                	mv	a2,a1
80005db0:	40a70533          	sub	a0,a4,a0
80005db4:	9532                	add	a0,a0,a2
80005db6:	8082                	ret
80005db8:	4609                	li	a2,2
80005dba:	feb67ae3          	bgeu	a2,a1,80005dae <strnlen+0x8c>
80005dbe:	bfcd                	j	80005db0 <strnlen+0x8e>

Disassembly of section .text.libc.__SEGGER_RTL_pow10f:

80005dc0 <__SEGGER_RTL_pow10f>:
80005dc0:	3f8006b7          	lui	a3,0x3f800
80005dc4:	f00687d3          	fmv.w.x	fa5,a3
80005dc8:	20f78553          	fmv.s	fa0,fa5
80005dcc:	c505                	beqz	a0,80005df4 <__SEGGER_RTL_pow10f+0x34>
80005dce:	41f55593          	srai	a1,a0,0x1f
80005dd2:	00b54633          	xor	a2,a0,a1
80005dd6:	40b605b3          	sub	a1,a2,a1
80005dda:	aec18613          	addi	a2,gp,-1300 # 80003384 <__SEGGER_RTL_aPower2f>
80005dde:	f0068553          	fmv.w.x	fa0,a3
80005de2:	0015f693          	andi	a3,a1,1
80005de6:	c681                	beqz	a3,80005dee <__SEGGER_RTL_pow10f+0x2e>
80005de8:	6218                	flw	fa4,0(a2)
80005dea:	10e57553          	fmul.s	fa0,fa0,fa4
80005dee:	8185                	srli	a1,a1,0x1
80005df0:	0611                	addi	a2,a2,4
80005df2:	f9e5                	bnez	a1,80005de2 <__SEGGER_RTL_pow10f+0x22>
80005df4:	00055463          	bgez	a0,80005dfc <__SEGGER_RTL_pow10f+0x3c>
80005df8:	18a7f553          	fdiv.s	fa0,fa5,fa0
80005dfc:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_putc:

80005dfe <__SEGGER_RTL_putc>:
80005dfe:	1141                	addi	sp,sp,-16
80005e00:	c606                	sw	ra,12(sp)
80005e02:	c422                	sw	s0,8(sp)
80005e04:	842a                	mv	s0,a0
80005e06:	4908                	lw	a0,16(a0)
80005e08:	00b103a3          	sb	a1,7(sp)
80005e0c:	c11d                	beqz	a0,80005e32 <__SEGGER_RTL_putc+0x34>
80005e0e:	4010                	lw	a2,0(s0)
80005e10:	4054                	lw	a3,4(s0)
80005e12:	06d67f63          	bgeu	a2,a3,80005e90 <__SEGGER_RTL_putc+0x92>
80005e16:	4850                	lw	a2,20(s0)
80005e18:	00160693          	addi	a3,a2,1
80005e1c:	9532                	add	a0,a0,a2
80005e1e:	c854                	sw	a3,20(s0)
80005e20:	00b50023          	sb	a1,0(a0)
80005e24:	4848                	lw	a0,20(s0)
80005e26:	4c0c                	lw	a1,24(s0)
80005e28:	06b51463          	bne	a0,a1,80005e90 <__SEGGER_RTL_putc+0x92>
80005e2c:	8522                	mv	a0,s0
80005e2e:	2885                	jal	80005e9e <__SEGGER_RTL_prin_flush>
80005e30:	a085                	j	80005e90 <__SEGGER_RTL_putc+0x92>
80005e32:	4448                	lw	a0,12(s0)
80005e34:	c105                	beqz	a0,80005e54 <__SEGGER_RTL_putc+0x56>
80005e36:	4010                	lw	a2,0(s0)
80005e38:	4054                	lw	a3,4(s0)
80005e3a:	04d67b63          	bgeu	a2,a3,80005e90 <__SEGGER_RTL_putc+0x92>
80005e3e:	00160713          	addi	a4,a2,1
80005e42:	8eb9                	xor	a3,a3,a4
80005e44:	0016b693          	seqz	a3,a3
80005e48:	16fd                	addi	a3,a3,-1 # 3f7fffff <_extram_size+0x3d7fffff>
80005e4a:	8df5                	and	a1,a1,a3
80005e4c:	9532                	add	a0,a0,a2
80005e4e:	00b50023          	sb	a1,0(a0)
80005e52:	a83d                	j	80005e90 <__SEGGER_RTL_putc+0x92>
80005e54:	4408                	lw	a0,8(s0)
80005e56:	c115                	beqz	a0,80005e7a <__SEGGER_RTL_putc+0x7c>
80005e58:	4010                	lw	a2,0(s0)
80005e5a:	4054                	lw	a3,4(s0)
80005e5c:	02d67a63          	bgeu	a2,a3,80005e90 <__SEGGER_RTL_putc+0x92>
80005e60:	00160713          	addi	a4,a2,1
80005e64:	060a                	slli	a2,a2,0x2
80005e66:	8eb9                	xor	a3,a3,a4
80005e68:	0016b693          	seqz	a3,a3
80005e6c:	16fd                	addi	a3,a3,-1
80005e6e:	8df5                	and	a1,a1,a3
80005e70:	0ff5f593          	zext.b	a1,a1
80005e74:	9532                	add	a0,a0,a2
80005e76:	c10c                	sw	a1,0(a0)
80005e78:	a821                	j	80005e90 <__SEGGER_RTL_putc+0x92>
80005e7a:	5014                	lw	a3,32(s0)
80005e7c:	ca91                	beqz	a3,80005e90 <__SEGGER_RTL_putc+0x92>
80005e7e:	4008                	lw	a0,0(s0)
80005e80:	404c                	lw	a1,4(s0)
80005e82:	00b57763          	bgeu	a0,a1,80005e90 <__SEGGER_RTL_putc+0x92>
80005e86:	00710593          	addi	a1,sp,7
80005e8a:	4605                	li	a2,1
80005e8c:	8522                	mv	a0,s0
80005e8e:	9682                	jalr	a3
80005e90:	4008                	lw	a0,0(s0)
80005e92:	0505                	addi	a0,a0,1
80005e94:	c008                	sw	a0,0(s0)
80005e96:	40b2                	lw	ra,12(sp)
80005e98:	4422                	lw	s0,8(sp)
80005e9a:	0141                	addi	sp,sp,16
80005e9c:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_prin_flush:

80005e9e <__SEGGER_RTL_prin_flush>:
80005e9e:	4950                	lw	a2,20(a0)
80005ea0:	ce19                	beqz	a2,80005ebe <__SEGGER_RTL_prin_flush+0x20>
80005ea2:	1141                	addi	sp,sp,-16
80005ea4:	c606                	sw	ra,12(sp)
80005ea6:	c422                	sw	s0,8(sp)
80005ea8:	842a                	mv	s0,a0
80005eaa:	5114                	lw	a3,32(a0)
80005eac:	c681                	beqz	a3,80005eb4 <__SEGGER_RTL_prin_flush+0x16>
80005eae:	480c                	lw	a1,16(s0)
80005eb0:	8522                	mv	a0,s0
80005eb2:	9682                	jalr	a3
80005eb4:	00042a23          	sw	zero,20(s0)
80005eb8:	40b2                	lw	ra,12(sp)
80005eba:	4422                	lw	s0,8(sp)
80005ebc:	0141                	addi	sp,sp,16
80005ebe:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_print_padding:

80005ec0 <__SEGGER_RTL_print_padding>:
80005ec0:	02c05963          	blez	a2,80005ef2 <__SEGGER_RTL_print_padding+0x32>
80005ec4:	1101                	addi	sp,sp,-32
80005ec6:	ce06                	sw	ra,28(sp)
80005ec8:	cc22                	sw	s0,24(sp)
80005eca:	ca26                	sw	s1,20(sp)
80005ecc:	c84a                	sw	s2,16(sp)
80005ece:	c64e                	sw	s3,12(sp)
80005ed0:	892e                	mv	s2,a1
80005ed2:	84aa                	mv	s1,a0
80005ed4:	00160413          	addi	s0,a2,1
80005ed8:	4985                	li	s3,1
80005eda:	8526                	mv	a0,s1
80005edc:	85ca                	mv	a1,s2
80005ede:	3705                	jal	80005dfe <__SEGGER_RTL_putc>
80005ee0:	147d                	addi	s0,s0,-1
80005ee2:	fe89ece3          	bltu	s3,s0,80005eda <__SEGGER_RTL_print_padding+0x1a>
80005ee6:	40f2                	lw	ra,28(sp)
80005ee8:	4462                	lw	s0,24(sp)
80005eea:	44d2                	lw	s1,20(sp)
80005eec:	4942                	lw	s2,16(sp)
80005eee:	49b2                	lw	s3,12(sp)
80005ef0:	6105                	addi	sp,sp,32
80005ef2:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_pre_padding:

80005ef4 <__SEGGER_RTL_pre_padding>:
80005ef4:	0105f693          	andi	a3,a1,16
80005ef8:	e699                	bnez	a3,80005f06 <__SEGGER_RTL_pre_padding+0x12>
80005efa:	2005f593          	andi	a1,a1,512
80005efe:	c589                	beqz	a1,80005f08 <__SEGGER_RTL_pre_padding+0x14>
80005f00:	03000593          	li	a1,48
80005f04:	bf75                	j	80005ec0 <__SEGGER_RTL_print_padding>
80005f06:	8082                	ret
80005f08:	02000593          	li	a1,32
80005f0c:	bf55                	j	80005ec0 <__SEGGER_RTL_print_padding>

Disassembly of section .text.libc.vfprintf:

80005f0e <vfprintf>:
80005f0e:	1141                	addi	sp,sp,-16
80005f10:	c606                	sw	ra,12(sp)
80005f12:	c422                	sw	s0,8(sp)
80005f14:	c226                	sw	s1,4(sp)
80005f16:	c04a                	sw	s2,0(sp)
80005f18:	8932                	mv	s2,a2
80005f1a:	84ae                	mv	s1,a1
80005f1c:	842a                	mv	s0,a0
80005f1e:	60d030ef          	jal	80009d2a <__SEGGER_RTL_current_locale>
80005f22:	85aa                	mv	a1,a0
80005f24:	8522                	mv	a0,s0
80005f26:	8626                	mv	a2,s1
80005f28:	86ca                	mv	a3,s2
80005f2a:	40b2                	lw	ra,12(sp)
80005f2c:	4422                	lw	s0,8(sp)
80005f2e:	4492                	lw	s1,4(sp)
80005f30:	4902                	lw	s2,0(sp)
80005f32:	0141                	addi	sp,sp,16
80005f34:	a009                	j	80005f36 <vfprintf_l>

Disassembly of section .text.libc.vfprintf_l:

80005f36 <vfprintf_l>:
80005f36:	142032ef          	jal	t0,80009078 <__riscv_save_10>
80005f3a:	7179                	addi	sp,sp,-48
80005f3c:	1080                	addi	s0,sp,96
80005f3e:	8936                	mv	s2,a3
80005f40:	89b2                	mv	s3,a2
80005f42:	8a2e                	mv	s4,a1
80005f44:	8aaa                	mv	s5,a0
80005f46:	0e0030ef          	jal	80009026 <__SEGGER_RTL_X_file_bufsize>
80005f4a:	8baa                	mv	s7,a0
80005f4c:	8b0a                	mv	s6,sp
80005f4e:	053d                	addi	a0,a0,15
80005f50:	9941                	andi	a0,a0,-16
80005f52:	40a104b3          	sub	s1,sp,a0
80005f56:	8126                	mv	sp,s1
80005f58:	fa840513          	addi	a0,s0,-88
80005f5c:	02400613          	li	a2,36
80005f60:	4581                	li	a1,0
80005f62:	4f9030ef          	jal	80009c5a <memset>
80005f66:	80000537          	lui	a0,0x80000
80005f6a:	800065b7          	lui	a1,0x80006
80005f6e:	fa258593          	addi	a1,a1,-94 # 80005fa2 <__SEGGER_RTL_stream_write>
80005f72:	157d                	addi	a0,a0,-1 # 7fffffff <_extram_size+0x7dffffff>
80005f74:	faa42623          	sw	a0,-84(s0)
80005f78:	fa942c23          	sw	s1,-72(s0)
80005f7c:	fd742023          	sw	s7,-64(s0)
80005f80:	fd442223          	sw	s4,-60(s0)
80005f84:	fcb42423          	sw	a1,-56(s0)
80005f88:	fd542623          	sw	s5,-52(s0)
80005f8c:	fa840513          	addi	a0,s0,-88
80005f90:	85ce                	mv	a1,s3
80005f92:	864a                	mv	a2,s2
80005f94:	2091                	jal	80005fd8 <__SEGGER_RTL_vfprintf>
80005f96:	815a                	mv	sp,s6
80005f98:	fa040113          	addi	sp,s0,-96
80005f9c:	6145                	addi	sp,sp,48
80005f9e:	10c0306f          	j	800090aa <__riscv_restore_8>

Disassembly of section .text.libc.__SEGGER_RTL_stream_write:

80005fa2 <__SEGGER_RTL_stream_write>:
80005fa2:	5154                	lw	a3,36(a0)
80005fa4:	852e                	mv	a0,a1
80005fa6:	4585                	li	a1,1
80005fa8:	1d00306f          	j	80009178 <fwrite>

Disassembly of section .text.libc.printf:

80005fac <printf>:
80005fac:	7179                	addi	sp,sp,-48
80005fae:	c606                	sw	ra,12(sp)
80005fb0:	82aa                	mv	t0,a0
80005fb2:	d23e                	sw	a5,36(sp)
80005fb4:	d442                	sw	a6,40(sp)
80005fb6:	d646                	sw	a7,44(sp)
80005fb8:	01200537          	lui	a0,0x1200
80005fbc:	04852503          	lw	a0,72(a0) # 1200048 <stdout>
80005fc0:	ca2e                	sw	a1,20(sp)
80005fc2:	cc32                	sw	a2,24(sp)
80005fc4:	ce36                	sw	a3,28(sp)
80005fc6:	d03a                	sw	a4,32(sp)
80005fc8:	084c                	addi	a1,sp,20
80005fca:	c42e                	sw	a1,8(sp)
80005fcc:	0850                	addi	a2,sp,20
80005fce:	8596                	mv	a1,t0
80005fd0:	3f3d                	jal	80005f0e <vfprintf>
80005fd2:	40b2                	lw	ra,12(sp)
80005fd4:	6145                	addi	sp,sp,48
80005fd6:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_vfprintf_short_float_long:

80005fd8 <__SEGGER_RTL_vfprintf>:
80005fd8:	098032ef          	jal	t0,80009070 <__riscv_save_12>
80005fdc:	7119                	addi	sp,sp,-128
80005fde:	fea2                	fsw	fs0,124(sp)
80005fe0:	fca6                	fsw	fs1,120(sp)
80005fe2:	faca                	fsw	fs2,116(sp)
80005fe4:	f8ce                	fsw	fs3,112(sp)
80005fe6:	f6d2                	fsw	fs4,108(sp)
80005fe8:	f4d6                	fsw	fs5,104(sp)
80005fea:	f2da                	fsw	fs6,100(sp)
80005fec:	f0de                	fsw	fs7,96(sp)
80005fee:	8cae                	mv	s9,a1
80005ff0:	89aa                	mv	s3,a0
80005ff2:	448d                	li	s1,3
80005ff4:	00052023          	sw	zero,0(a0)
80005ff8:	4d41                	li	s10,16
80005ffa:	05e00c13          	li	s8,94
80005ffe:	4929                	li	s2,10
80006000:	f00009d3          	fmv.w.x	fs3,zero
80006004:	66666537          	lui	a0,0x66666
80006008:	41200437          	lui	s0,0x41200
8000600c:	3f8006b7          	lui	a3,0x3f800
80006010:	777d                	lui	a4,0xfffff
80006012:	555557b7          	lui	a5,0x55555
80006016:	c601aa07          	flw	fs4,-928(gp) # 800034f8 <.Lmerged_single>
8000601a:	f0040453          	fmv.w.x	fs0,s0
8000601e:	42c805b7          	lui	a1,0x42c80
80006022:	f0068ad3          	fmv.w.x	fs5,a3
80006026:	51eb86b7          	lui	a3,0x51eb8
8000602a:	f0058b53          	fmv.w.x	fs6,a1
8000602e:	3f0005b7          	lui	a1,0x3f000
80006032:	f0058bd3          	fmv.w.x	fs7,a1
80006036:	000205b7          	lui	a1,0x20
8000603a:	66750513          	addi	a0,a0,1639 # 66666667 <_extram_size+0x64666667>
8000603e:	cc2a                	sw	a0,24(sp)
80006040:	7ff70513          	addi	a0,a4,2047 # fffff7ff <__AHB_SRAM_segment_end__+0xfdf77ff>
80006044:	ca2a                	sw	a0,20(sp)
80006046:	55678513          	addi	a0,a5,1366 # 55555556 <_extram_size+0x53555556>
8000604a:	c42a                	sw	a0,8(sp)
8000604c:	51f68513          	addi	a0,a3,1311 # 51eb851f <_extram_size+0x4feb851f>
80006050:	c82a                	sw	a0,16(sp)
80006052:	02158513          	addi	a0,a1,33 # 20021 <__AHB_SRAM_segment_size__+0x18021>
80006056:	ce2a                	sw	a0,28(sp)
80006058:	04aa                	slli	s1,s1,0xa
8000605a:	d026                	sw	s1,32(sp)
8000605c:	84b2                	mv	s1,a2
8000605e:	4505                	li	a0,1
80006060:	052e                	slli	a0,a0,0xb
80006062:	c62a                	sw	a0,12(sp)
80006064:	b0418d93          	addi	s11,gp,-1276 # 8000339c <.LJTI0_0>
80006068:	000cc583          	lbu	a1,0(s9)
8000606c:	02500513          	li	a0,37
80006070:	00a58863          	beq	a1,a0,80006080 <__SEGGER_RTL_vfprintf+0xa8>
80006074:	4c058be3          	beqz	a1,80006d4a <__SEGGER_RTL_vfprintf+0xd72>
80006078:	0c85                	addi	s9,s9,1
8000607a:	854e                	mv	a0,s3
8000607c:	3349                	jal	80005dfe <__SEGGER_RTL_putc>
8000607e:	b7ed                	j	80006068 <__SEGGER_RTL_vfprintf+0x90>
80006080:	4b01                	li	s6,0
80006082:	0c8d                	addi	s9,s9,3
80006084:	ffecc503          	lbu	a0,-2(s9)
80006088:	fe050593          	addi	a1,a0,-32
8000608c:	00bd6b63          	bltu	s10,a1,800060a2 <__SEGGER_RTL_vfprintf+0xca>
80006090:	058a                	slli	a1,a1,0x2
80006092:	95ee                	add	a1,a1,s11
80006094:	4190                	lw	a2,0(a1)
80006096:	08000593          	li	a1,128
8000609a:	8602                	jr	a2
8000609c:	04000593          	li	a1,64
800060a0:	a831                	j	800060bc <__SEGGER_RTL_vfprintf+0xe4>
800060a2:	03851163          	bne	a0,s8,800060c4 <__SEGGER_RTL_vfprintf+0xec>
800060a6:	6585                	lui	a1,0x1
800060a8:	a811                	j	800060bc <__SEGGER_RTL_vfprintf+0xe4>
800060aa:	45c1                	li	a1,16
800060ac:	a801                	j	800060bc <__SEGGER_RTL_vfprintf+0xe4>
800060ae:	20000593          	li	a1,512
800060b2:	a029                	j	800060bc <__SEGGER_RTL_vfprintf+0xe4>
800060b4:	65a1                	lui	a1,0x8
800060b6:	a019                	j	800060bc <__SEGGER_RTL_vfprintf+0xe4>
800060b8:	02000593          	li	a1,32
800060bc:	00bb6b33          	or	s6,s6,a1
800060c0:	0c85                	addi	s9,s9,1
800060c2:	b7c9                	j	80006084 <__SEGGER_RTL_vfprintf+0xac>
800060c4:	fd050593          	addi	a1,a0,-48
800060c8:	0ff5f593          	zext.b	a1,a1
800060cc:	1cfd                	addi	s9,s9,-1
800060ce:	4625                	li	a2,9
800060d0:	04b66263          	bltu	a2,a1,80006114 <__SEGGER_RTL_vfprintf+0x13c>
800060d4:	4581                	li	a1,0
800060d6:	0ff57613          	zext.b	a2,a0
800060da:	000cc503          	lbu	a0,0(s9)
800060de:	032585b3          	mul	a1,a1,s2
800060e2:	95b2                	add	a1,a1,a2
800060e4:	fd058593          	addi	a1,a1,-48 # 7fd0 <__FLASH_segment_used_size__+0x994>
800060e8:	fd050613          	addi	a2,a0,-48
800060ec:	0ff67613          	zext.b	a2,a2
800060f0:	0c85                	addi	s9,s9,1
800060f2:	ff2662e3          	bltu	a2,s2,800060d6 <__SEGGER_RTL_vfprintf+0xfe>
800060f6:	a005                	j	80006116 <__SEGGER_RTL_vfprintf+0x13e>
800060f8:	408c                	lw	a1,0(s1)
800060fa:	0491                	addi	s1,s1,4
800060fc:	fffcc503          	lbu	a0,-1(s9)
80006100:	01b5d693          	srli	a3,a1,0x1b
80006104:	8ac1                	andi	a3,a3,16
80006106:	0166eb33          	or	s6,a3,s6
8000610a:	41f5d693          	srai	a3,a1,0x1f
8000610e:	8db5                	xor	a1,a1,a3
80006110:	8d95                	sub	a1,a1,a3
80006112:	a011                	j	80006116 <__SEGGER_RTL_vfprintf+0x13e>
80006114:	4581                	li	a1,0
80006116:	02e00613          	li	a2,46
8000611a:	00c51f63          	bne	a0,a2,80006138 <__SEGGER_RTL_vfprintf+0x160>
8000611e:	000cc503          	lbu	a0,0(s9)
80006122:	02a00613          	li	a2,42
80006126:	00c51b63          	bne	a0,a2,8000613c <__SEGGER_RTL_vfprintf+0x164>
8000612a:	0004aa83          	lw	s5,0(s1)
8000612e:	001cc503          	lbu	a0,1(s9)
80006132:	0491                	addi	s1,s1,4
80006134:	0c89                	addi	s9,s9,2
80006136:	a825                	j	8000616e <__SEGGER_RTL_vfprintf+0x196>
80006138:	4a81                	li	s5,0
8000613a:	a099                	j	80006180 <__SEGGER_RTL_vfprintf+0x1a8>
8000613c:	fd050613          	addi	a2,a0,-48
80006140:	0ff67613          	zext.b	a2,a2
80006144:	0c85                	addi	s9,s9,1
80006146:	4a81                	li	s5,0
80006148:	46a5                	li	a3,9
8000614a:	02c6e963          	bltu	a3,a2,8000617c <__SEGGER_RTL_vfprintf+0x1a4>
8000614e:	0ff57613          	zext.b	a2,a0
80006152:	000cc503          	lbu	a0,0(s9)
80006156:	032a86b3          	mul	a3,s5,s2
8000615a:	9636                	add	a2,a2,a3
8000615c:	fd060a93          	addi	s5,a2,-48
80006160:	fd050613          	addi	a2,a0,-48
80006164:	0ff67613          	zext.b	a2,a2
80006168:	0c85                	addi	s9,s9,1
8000616a:	ff2662e3          	bltu	a2,s2,8000614e <__SEGGER_RTL_vfprintf+0x176>
8000616e:	fffac613          	not	a2,s5
80006172:	827d                	srli	a2,a2,0x1f
80006174:	0622                	slli	a2,a2,0x8
80006176:	00cb6b33          	or	s6,s6,a2
8000617a:	a019                	j	80006180 <__SEGGER_RTL_vfprintf+0x1a8>
8000617c:	100b6b13          	ori	s6,s6,256
80006180:	f9850613          	addi	a2,a0,-104
80006184:	00761693          	slli	a3,a2,0x7
80006188:	0662                	slli	a2,a2,0x18
8000618a:	8265                	srli	a2,a2,0x19
8000618c:	8e55                	or	a2,a2,a3
8000618e:	0ff67613          	zext.b	a2,a2
80006192:	46a5                	li	a3,9
80006194:	04c6ef63          	bltu	a3,a2,800061f2 <__SEGGER_RTL_vfprintf+0x21a>
80006198:	060a                	slli	a2,a2,0x2
8000619a:	b4818693          	addi	a3,gp,-1208 # 800033e0 <.LJTI0_1>
8000619e:	9636                	add	a2,a2,a3
800061a0:	4210                	lw	a2,0(a2)
800061a2:	8602                	jr	a2
800061a4:	000cc503          	lbu	a0,0(s9)
800061a8:	0c85                	addi	s9,s9,1
800061aa:	a0a1                	j	800061f2 <__SEGGER_RTL_vfprintf+0x21a>
800061ac:	000cc503          	lbu	a0,0(s9)
800061b0:	06c00613          	li	a2,108
800061b4:	02c51863          	bne	a0,a2,800061e4 <__SEGGER_RTL_vfprintf+0x20c>
800061b8:	001cc503          	lbu	a0,1(s9)
800061bc:	0c89                	addi	s9,s9,2
800061be:	a005                	j	800061de <__SEGGER_RTL_vfprintf+0x206>
800061c0:	000cc503          	lbu	a0,0(s9)
800061c4:	06800613          	li	a2,104
800061c8:	02c51263          	bne	a0,a2,800061ec <__SEGGER_RTL_vfprintf+0x214>
800061cc:	001cc503          	lbu	a0,1(s9)
800061d0:	0c89                	addi	s9,s9,2
800061d2:	008b6b13          	ori	s6,s6,8
800061d6:	a831                	j	800061f2 <__SEGGER_RTL_vfprintf+0x21a>
800061d8:	000cc503          	lbu	a0,0(s9)
800061dc:	0c85                	addi	s9,s9,1
800061de:	002b6b13          	ori	s6,s6,2
800061e2:	a801                	j	800061f2 <__SEGGER_RTL_vfprintf+0x21a>
800061e4:	0c85                	addi	s9,s9,1
800061e6:	001b6b13          	ori	s6,s6,1
800061ea:	a021                	j	800061f2 <__SEGGER_RTL_vfprintf+0x21a>
800061ec:	0c85                	addi	s9,s9,1
800061ee:	004b6b13          	ori	s6,s6,4
800061f2:	00b02633          	sgtz	a2,a1
800061f6:	40c00633          	neg	a2,a2
800061fa:	00b67bb3          	and	s7,a2,a1
800061fe:	04600593          	li	a1,70
80006202:	02a5d263          	bge	a1,a0,80006226 <__SEGGER_RTL_vfprintf+0x24e>
80006206:	f9d50593          	addi	a1,a0,-99
8000620a:	4655                	li	a2,21
8000620c:	04b66863          	bltu	a2,a1,8000625c <__SEGGER_RTL_vfprintf+0x284>
80006210:	058a                	slli	a1,a1,0x2
80006212:	b7018613          	addi	a2,gp,-1168 # 80003408 <.LJTI0_2>
80006216:	95b2                	add	a1,a1,a2
80006218:	418c                	lw	a1,0(a1)
8000621a:	8582                	jr	a1
8000621c:	d402                	sw	zero,40(sp)
8000621e:	6591                	lui	a1,0x4
80006220:	00bb6a33          	or	s4,s6,a1
80006224:	a231                	j	80006330 <__SEGGER_RTL_vfprintf+0x358>
80006226:	04400593          	li	a1,68
8000622a:	02a5d263          	bge	a1,a0,8000624e <__SEGGER_RTL_vfprintf+0x276>
8000622e:	04500593          	li	a1,69
80006232:	04b50863          	beq	a0,a1,80006282 <__SEGGER_RTL_vfprintf+0x2aa>
80006236:	04600593          	li	a1,70
8000623a:	e2b517e3          	bne	a0,a1,80006068 <__SEGGER_RTL_vfprintf+0x90>
8000623e:	6509                	lui	a0,0x2
80006240:	00ab6b33          	or	s6,s6,a0
80006244:	85a6                	mv	a1,s1
80006246:	5502                	lw	a0,32(sp)
80006248:	c0050513          	addi	a0,a0,-1024 # 1c00 <__NOR_CFG_OPTION_segment_size__+0x1000>
8000624c:	accd                	j	8000653e <__SEGGER_RTL_vfprintf+0x566>
8000624e:	02500593          	li	a1,37
80006252:	5ab51063          	bne	a0,a1,800067f2 <__SEGGER_RTL_vfprintf+0x81a>
80006256:	02500593          	li	a1,37
8000625a:	b505                	j	8000607a <__SEGGER_RTL_vfprintf+0xa2>
8000625c:	04700593          	li	a1,71
80006260:	2cb50a63          	beq	a0,a1,80006534 <__SEGGER_RTL_vfprintf+0x55c>
80006264:	05800593          	li	a1,88
80006268:	e0b510e3          	bne	a0,a1,80006068 <__SEGGER_RTL_vfprintf+0x90>
8000626c:	6589                	lui	a1,0x2
8000626e:	00bb6b33          	or	s6,s6,a1
80006272:	07800593          	li	a1,120
80006276:	08b50f63          	beq	a0,a1,80006314 <__SEGGER_RTL_vfprintf+0x33c>
8000627a:	658d                	lui	a1,0x3
8000627c:	05858593          	addi	a1,a1,88 # 3058 <__BOOT_HEADER_segment_size__+0x1058>
80006280:	a869                	j	8000631a <__SEGGER_RTL_vfprintf+0x342>
80006282:	6509                	lui	a0,0x2
80006284:	00ab6b33          	or	s6,s6,a0
80006288:	85a6                	mv	a1,s1
8000628a:	400b6493          	ori	s1,s6,1024
8000628e:	ac55                	j	80006542 <__SEGGER_RTL_vfprintf+0x56a>
80006290:	100b7593          	andi	a1,s6,256
80006294:	c199                	beqz	a1,8000629a <__SEGGER_RTL_vfprintf+0x2c2>
80006296:	dffb7b13          	andi	s6,s6,-513
8000629a:	d402                	sw	zero,40(sp)
8000629c:	8a5a                	mv	s4,s6
8000629e:	a849                	j	80006330 <__SEGGER_RTL_vfprintf+0x358>
800062a0:	d25e                	sw	s7,36(sp)
800062a2:	4b81                	li	s7,0
800062a4:	0004ac03          	lw	s8,0(s1)
800062a8:	0491                	addi	s1,s1,4
800062aa:	018b1593          	slli	a1,s6,0x18
800062ae:	85fd                	srai	a1,a1,0x1f
800062b0:	0235f593          	andi	a1,a1,35
800062b4:	d42e                	sw	a1,40(sp)
800062b6:	100b6a13          	ori	s4,s6,256
800062ba:	4aa1                	li	s5,8
800062bc:	ac31                	j	800064d8 <__SEGGER_RTL_vfprintf+0x500>
800062be:	8aa6                	mv	s5,s1
800062c0:	0004c483          	lbu	s1,0(s1)
800062c4:	0a91                	addi	s5,s5,4
800062c6:	fffb8a13          	addi	s4,s7,-1
800062ca:	854e                	mv	a0,s3
800062cc:	85da                	mv	a1,s6
800062ce:	8652                	mv	a2,s4
800062d0:	3115                	jal	80005ef4 <__SEGGER_RTL_pre_padding>
800062d2:	854e                	mv	a0,s3
800062d4:	85a6                	mv	a1,s1
800062d6:	3625                	jal	80005dfe <__SEGGER_RTL_putc>
800062d8:	84d6                	mv	s1,s5
800062da:	a649                	j	8000665c <__SEGGER_RTL_vfprintf+0x684>
800062dc:	4088                	lw	a0,0(s1)
800062de:	008b7593          	andi	a1,s6,8
800062e2:	50059b63          	bnez	a1,800067f8 <__SEGGER_RTL_vfprintf+0x820>
800062e6:	0009a583          	lw	a1,0(s3)
800062ea:	002b7413          	andi	s0,s6,2
800062ee:	54041c63          	bnez	s0,80006846 <__SEGGER_RTL_vfprintf+0x86e>
800062f2:	c10c                	sw	a1,0(a0)
800062f4:	aba1                	j	8000684c <__SEGGER_RTL_vfprintf+0x874>
800062f6:	4088                	lw	a0,0(s1)
800062f8:	0491                	addi	s1,s1,4
800062fa:	ae11                	j	8000660e <__SEGGER_RTL_vfprintf+0x636>
800062fc:	100b7593          	andi	a1,s6,256
80006300:	8a5a                	mv	s4,s6
80006302:	c199                	beqz	a1,80006308 <__SEGGER_RTL_vfprintf+0x330>
80006304:	dffb7a13          	andi	s4,s6,-513
80006308:	0b62                	slli	s6,s6,0x18
8000630a:	405b5593          	srai	a1,s6,0x5
8000630e:	81f9                	srli	a1,a1,0x1e
80006310:	0592                	slli	a1,a1,0x4
80006312:	a831                	j	8000632e <__SEGGER_RTL_vfprintf+0x356>
80006314:	658d                	lui	a1,0x3
80006316:	07858593          	addi	a1,a1,120 # 3078 <__BOOT_HEADER_segment_size__+0x1078>
8000631a:	100b7613          	andi	a2,s6,256
8000631e:	8a5a                	mv	s4,s6
80006320:	c219                	beqz	a2,80006326 <__SEGGER_RTL_vfprintf+0x34e>
80006322:	dffb7a13          	andi	s4,s6,-513
80006326:	0b62                	slli	s6,s6,0x18
80006328:	41fb5613          	srai	a2,s6,0x1f
8000632c:	8df1                	and	a1,a1,a2
8000632e:	d42e                	sw	a1,40(sp)
80006330:	002a7613          	andi	a2,s4,2
80006334:	011a1693          	slli	a3,s4,0x11
80006338:	004a7593          	andi	a1,s4,4
8000633c:	d25e                	sw	s7,36(sp)
8000633e:	0006c663          	bltz	a3,8000634a <__SEGGER_RTL_vfprintf+0x372>
80006342:	e20d                	bnez	a2,80006364 <__SEGGER_RTL_vfprintf+0x38c>
80006344:	00448693          	addi	a3,s1,4
80006348:	a02d                	j	80006372 <__SEGGER_RTL_vfprintf+0x39a>
8000634a:	e229                	bnez	a2,8000638c <__SEGGER_RTL_vfprintf+0x3b4>
8000634c:	0004ac03          	lw	s8,0(s1)
80006350:	00448693          	addi	a3,s1,4
80006354:	41fc5b93          	srai	s7,s8,0x1f
80006358:	c5a1                	beqz	a1,800063a0 <__SEGGER_RTL_vfprintf+0x3c8>
8000635a:	010c1593          	slli	a1,s8,0x10
8000635e:	4105dc13          	srai	s8,a1,0x10
80006362:	a0b1                	j	800063ae <__SEGGER_RTL_vfprintf+0x3d6>
80006364:	00748613          	addi	a2,s1,7
80006368:	ff867493          	andi	s1,a2,-8
8000636c:	40d0                	lw	a2,4(s1)
8000636e:	00848693          	addi	a3,s1,8
80006372:	0004ac03          	lw	s8,0(s1)
80006376:	e9a9                	bnez	a1,800063c8 <__SEGGER_RTL_vfprintf+0x3f0>
80006378:	008a7593          	andi	a1,s4,8
8000637c:	c199                	beqz	a1,80006382 <__SEGGER_RTL_vfprintf+0x3aa>
8000637e:	0ffc7c13          	zext.b	s8,s8
80006382:	818d                	srli	a1,a1,0x3
80006384:	15fd                	addi	a1,a1,-1
80006386:	00c5fbb3          	and	s7,a1,a2
8000638a:	a095                	j	800063ee <__SEGGER_RTL_vfprintf+0x416>
8000638c:	00748613          	addi	a2,s1,7
80006390:	9a61                	andi	a2,a2,-8
80006392:	00062c03          	lw	s8,0(a2)
80006396:	00462b83          	lw	s7,4(a2)
8000639a:	00860693          	addi	a3,a2,8
8000639e:	fdd5                	bnez	a1,8000635a <__SEGGER_RTL_vfprintf+0x382>
800063a0:	008a7593          	andi	a1,s4,8
800063a4:	c599                	beqz	a1,800063b2 <__SEGGER_RTL_vfprintf+0x3da>
800063a6:	018c1593          	slli	a1,s8,0x18
800063aa:	4185dc13          	srai	s8,a1,0x18
800063ae:	41f5db93          	srai	s7,a1,0x1f
800063b2:	020bc063          	bltz	s7,800063d2 <__SEGGER_RTL_vfprintf+0x3fa>
800063b6:	020a7593          	andi	a1,s4,32
800063ba:	e59d                	bnez	a1,800063e8 <__SEGGER_RTL_vfprintf+0x410>
800063bc:	040a7593          	andi	a1,s4,64
800063c0:	c59d                	beqz	a1,800063ee <__SEGGER_RTL_vfprintf+0x416>
800063c2:	02000593          	li	a1,32
800063c6:	a01d                	j	800063ec <__SEGGER_RTL_vfprintf+0x414>
800063c8:	4b81                	li	s7,0
800063ca:	0c42                	slli	s8,s8,0x10
800063cc:	010c5c13          	srli	s8,s8,0x10
800063d0:	a839                	j	800063ee <__SEGGER_RTL_vfprintf+0x416>
800063d2:	018035b3          	snez	a1,s8
800063d6:	41800c33          	neg	s8,s8
800063da:	41700633          	neg	a2,s7
800063de:	40b60bb3          	sub	s7,a2,a1
800063e2:	02d00593          	li	a1,45
800063e6:	a019                	j	800063ec <__SEGGER_RTL_vfprintf+0x414>
800063e8:	02b00593          	li	a1,43
800063ec:	d42e                	sw	a1,40(sp)
800063ee:	100a7593          	andi	a1,s4,256
800063f2:	c199                	beqz	a1,800063f8 <__SEGGER_RTL_vfprintf+0x420>
800063f4:	dffa7a13          	andi	s4,s4,-513
800063f8:	100a7593          	andi	a1,s4,256
800063fc:	e191                	bnez	a1,80006400 <__SEGGER_RTL_vfprintf+0x428>
800063fe:	4a85                	li	s5,1
80006400:	f9c50593          	addi	a1,a0,-100 # 1f9c <__NOR_CFG_OPTION_segment_size__+0x139c>
80006404:	4651                	li	a2,20
80006406:	0cb66463          	bltu	a2,a1,800064ce <__SEGGER_RTL_vfprintf+0x4f6>
8000640a:	4672                	lw	a2,28(sp)
8000640c:	00b65633          	srl	a2,a2,a1
80006410:	8a05                	andi	a2,a2,1
80006412:	ea31                	bnez	a2,80006466 <__SEGGER_RTL_vfprintf+0x48e>
80006414:	00101637          	lui	a2,0x101
80006418:	00b65633          	srl	a2,a2,a1
8000641c:	8a05                	andi	a2,a2,1
8000641e:	ee45                	bnez	a2,800064d6 <__SEGGER_RTL_vfprintf+0x4fe>
80006420:	462d                	li	a2,11
80006422:	0ac59663          	bne	a1,a2,800064ce <__SEGGER_RTL_vfprintf+0x4f6>
80006426:	8736                	mv	a4,a3
80006428:	4b01                	li	s6,0
8000642a:	017c6533          	or	a0,s8,s7
8000642e:	c915                	beqz	a0,80006462 <__SEGGER_RTL_vfprintf+0x48a>
80006430:	003c5513          	srli	a0,s8,0x3
80006434:	01db9593          	slli	a1,s7,0x1d
80006438:	8dc9                	or	a1,a1,a0
8000643a:	04610513          	addi	a0,sp,70
8000643e:	007c7613          	andi	a2,s8,7
80006442:	8c2e                	mv	s8,a1
80006444:	0b05                	addi	s6,s6,1
80006446:	003bdb93          	srli	s7,s7,0x3
8000644a:	818d                	srli	a1,a1,0x3
8000644c:	03060613          	addi	a2,a2,48 # 101030 <__AXI_SRAM_segment_size__+0x81030>
80006450:	017c66b3          	or	a3,s8,s7
80006454:	00c50023          	sb	a2,0(a0)
80006458:	01db9613          	slli	a2,s7,0x1d
8000645c:	8dd1                	or	a1,a1,a2
8000645e:	0505                	addi	a0,a0,1
80006460:	fef9                	bnez	a3,8000643e <__SEGGER_RTL_vfprintf+0x466>
80006462:	d63a                	sw	a4,44(sp)
80006464:	aca5                	j	800066dc <__SEGGER_RTL_vfprintf+0x704>
80006466:	d636                	sw	a3,44(sp)
80006468:	017c6533          	or	a0,s8,s7
8000646c:	c171                	beqz	a0,80006530 <__SEGGER_RTL_vfprintf+0x558>
8000646e:	4b01                	li	s6,0
80006470:	6521                	lui	a0,0x8
80006472:	00aa74b3          	and	s1,s4,a0
80006476:	c085                	beqz	s1,80006496 <__SEGGER_RTL_vfprintf+0x4be>
80006478:	003b7513          	andi	a0,s6,3
8000647c:	458d                	li	a1,3
8000647e:	00b51c63          	bne	a0,a1,80006496 <__SEGGER_RTL_vfprintf+0x4be>
80006482:	04610413          	addi	s0,sp,70
80006486:	01640533          	add	a0,s0,s6
8000648a:	02c00593          	li	a1,44
8000648e:	00b50023          	sb	a1,0(a0) # 8000 <__AHB_SRAM_segment_size__>
80006492:	0b05                	addi	s6,s6,1
80006494:	a019                	j	8000649a <__SEGGER_RTL_vfprintf+0x4c2>
80006496:	04610413          	addi	s0,sp,70
8000649a:	4629                	li	a2,10
8000649c:	8562                	mv	a0,s8
8000649e:	85de                	mv	a1,s7
800064a0:	4681                	li	a3,0
800064a2:	6cd020ef          	jal	8000936e <__udivdi3>
800064a6:	001bb613          	seqz	a2,s7
800064aa:	032506b3          	mul	a3,a0,s2
800064ae:	01640733          	add	a4,s0,s6
800064b2:	40dc06b3          	sub	a3,s8,a3
800064b6:	00ac3793          	sltiu	a5,s8,10
800064ba:	8e7d                	and	a2,a2,a5
800064bc:	0306e693          	ori	a3,a3,48
800064c0:	00d70023          	sb	a3,0(a4)
800064c4:	0b05                	addi	s6,s6,1
800064c6:	8c2a                	mv	s8,a0
800064c8:	8bae                	mv	s7,a1
800064ca:	d655                	beqz	a2,80006476 <__SEGGER_RTL_vfprintf+0x49e>
800064cc:	ac01                	j	800066dc <__SEGGER_RTL_vfprintf+0x704>
800064ce:	05800593          	li	a1,88
800064d2:	20b51363          	bne	a0,a1,800066d8 <__SEGGER_RTL_vfprintf+0x700>
800064d6:	84b6                	mv	s1,a3
800064d8:	017c6533          	or	a0,s8,s7
800064dc:	d626                	sw	s1,44(sp)
800064de:	c929                	beqz	a0,80006530 <__SEGGER_RTL_vfprintf+0x558>
800064e0:	012a1593          	slli	a1,s4,0x12
800064e4:	8000a537          	lui	a0,0x8000a
800064e8:	f3450513          	addi	a0,a0,-204 # 80009f34 <__SEGGER_RTL_hex_lc>
800064ec:	0005d663          	bgez	a1,800064f8 <__SEGGER_RTL_vfprintf+0x520>
800064f0:	8000a537          	lui	a0,0x8000a
800064f4:	f2450513          	addi	a0,a0,-220 # 80009f24 <__SEGGER_RTL_hex_uc>
800064f8:	4b01                	li	s6,0
800064fa:	004c5593          	srli	a1,s8,0x4
800064fe:	01cb9613          	slli	a2,s7,0x1c
80006502:	8e4d                	or	a2,a2,a1
80006504:	04610593          	addi	a1,sp,70
80006508:	00fc7693          	andi	a3,s8,15
8000650c:	8c32                	mv	s8,a2
8000650e:	004bdb93          	srli	s7,s7,0x4
80006512:	8211                	srli	a2,a2,0x4
80006514:	96aa                	add	a3,a3,a0
80006516:	017c6733          	or	a4,s8,s7
8000651a:	0006c683          	lbu	a3,0(a3)
8000651e:	01cb9793          	slli	a5,s7,0x1c
80006522:	8e5d                	or	a2,a2,a5
80006524:	0b05                	addi	s6,s6,1
80006526:	00d58023          	sb	a3,0(a1)
8000652a:	0585                	addi	a1,a1,1
8000652c:	ff71                	bnez	a4,80006508 <__SEGGER_RTL_vfprintf+0x530>
8000652e:	a27d                	j	800066dc <__SEGGER_RTL_vfprintf+0x704>
80006530:	4b01                	li	s6,0
80006532:	a26d                	j	800066dc <__SEGGER_RTL_vfprintf+0x704>
80006534:	6509                	lui	a0,0x2
80006536:	00ab6b33          	or	s6,s6,a0
8000653a:	85a6                	mv	a1,s1
8000653c:	5502                	lw	a0,32(sp)
8000653e:	00ab64b3          	or	s1,s6,a0
80006542:	0024f513          	andi	a0,s1,2
80006546:	ed11                	bnez	a0,80006562 <__SEGGER_RTL_vfprintf+0x58a>
80006548:	00758513          	addi	a0,a1,7
8000654c:	ff857613          	andi	a2,a0,-8
80006550:	4208                	lw	a0,0(a2)
80006552:	424c                	lw	a1,4(a2)
80006554:	0621                	addi	a2,a2,8
80006556:	d632                	sw	a2,44(sp)
80006558:	d0aff0ef          	jal	80005a62 <__truncdfsf2>
8000655c:	20a504d3          	fmv.s	fs1,fa0
80006560:	a015                	j	80006584 <__SEGGER_RTL_vfprintf+0x5ac>
80006562:	842e                	mv	s0,a1
80006564:	4188                	lw	a0,0(a1)
80006566:	410c                	lw	a1,0(a0)
80006568:	4150                	lw	a2,4(a0)
8000656a:	4514                	lw	a3,8(a0)
8000656c:	4558                	lw	a4,12(a0)
8000656e:	0411                	addi	s0,s0,4 # 41200004 <_extram_size+0x3f200004>
80006570:	1808                	addi	a0,sp,48
80006572:	d82e                	sw	a1,48(sp)
80006574:	da32                	sw	a2,52(sp)
80006576:	dc36                	sw	a3,56(sp)
80006578:	de3a                	sw	a4,60(sp)
8000657a:	50f020ef          	jal	80009288 <__trunctfsf2>
8000657e:	20a504d3          	fmv.s	fs1,fa0
80006582:	d622                	sw	s0,44(sp)
80006584:	1004f513          	andi	a0,s1,256
80006588:	e111                	bnez	a0,8000658c <__SEGGER_RTL_vfprintf+0x5b4>
8000658a:	4a99                	li	s5,6
8000658c:	000a9863          	bnez	s5,8000659c <__SEGGER_RTL_vfprintf+0x5c4>
80006590:	5582                	lw	a1,32(sp)
80006592:	00b4f533          	and	a0,s1,a1
80006596:	8d2d                	xor	a0,a0,a1
80006598:	00153a93          	seqz	s5,a0
8000659c:	20948553          	fmv.s	fa0,fs1
800065a0:	d62ff0ef          	jal	80005b02 <__SEGGER_RTL_float32_isinf>
800065a4:	c105                	beqz	a0,800065c4 <__SEGGER_RTL_vfprintf+0x5ec>
800065a6:	a1349553          	flt.s	a0,fs1,fs3
800065aa:	6589                	lui	a1,0x2
800065ac:	8de5                	and	a1,a1,s1
800065ae:	cd0d                	beqz	a0,800065e8 <__SEGGER_RTL_vfprintf+0x610>
800065b0:	8000a537          	lui	a0,0x8000a
800065b4:	e9250513          	addi	a0,a0,-366 # 80009e92 <.L.str.2>
800065b8:	c9a1                	beqz	a1,80006608 <__SEGGER_RTL_vfprintf+0x630>
800065ba:	8000a537          	lui	a0,0x8000a
800065be:	e8d50513          	addi	a0,a0,-371 # 80009e8d <.L.str.1>
800065c2:	a099                	j	80006608 <__SEGGER_RTL_vfprintf+0x630>
800065c4:	20948553          	fmv.s	fa0,fs1
800065c8:	d30ff0ef          	jal	80005af8 <__SEGGER_RTL_float32_isnan>
800065cc:	c155                	beqz	a0,80006670 <__SEGGER_RTL_vfprintf+0x698>
800065ce:	01249593          	slli	a1,s1,0x12
800065d2:	8000a537          	lui	a0,0x8000a
800065d6:	f4850513          	addi	a0,a0,-184 # 80009f48 <.L.str.6>
800065da:	0205d763          	bgez	a1,80006608 <__SEGGER_RTL_vfprintf+0x630>
800065de:	8000a537          	lui	a0,0x8000a
800065e2:	f4450513          	addi	a0,a0,-188 # 80009f44 <.L.str.5>
800065e6:	a00d                	j	80006608 <__SEGGER_RTL_vfprintf+0x630>
800065e8:	c591                	beqz	a1,800065f4 <__SEGGER_RTL_vfprintf+0x61c>
800065ea:	8000a5b7          	lui	a1,0x8000a
800065ee:	e9758593          	addi	a1,a1,-361 # 80009e97 <.L.str.3>
800065f2:	a029                	j	800065fc <__SEGGER_RTL_vfprintf+0x624>
800065f4:	8000a5b7          	lui	a1,0x8000a
800065f8:	e9c58593          	addi	a1,a1,-356 # 80009e9c <.L.str.4>
800065fc:	00158513          	addi	a0,a1,1
80006600:	0204f613          	andi	a2,s1,32
80006604:	c211                	beqz	a2,80006608 <__SEGGER_RTL_vfprintf+0x630>
80006606:	852e                	mv	a0,a1
80006608:	eff4fb13          	andi	s6,s1,-257
8000660c:	54b2                	lw	s1,44(sp)
8000660e:	17118413          	addi	s0,gp,369 # 80003a09 <.L.str>
80006612:	c111                	beqz	a0,80006616 <__SEGGER_RTL_vfprintf+0x63e>
80006614:	842a                	mv	s0,a0
80006616:	100b7513          	andi	a0,s6,256
8000661a:	e509                	bnez	a0,80006624 <__SEGGER_RTL_vfprintf+0x64c>
8000661c:	8522                	mv	a0,s0
8000661e:	6a4030ef          	jal	80009cc2 <strlen>
80006622:	a029                	j	8000662c <__SEGGER_RTL_vfprintf+0x654>
80006624:	8522                	mv	a0,s0
80006626:	85d6                	mv	a1,s5
80006628:	efaff0ef          	jal	80005d22 <strnlen>
8000662c:	8aaa                	mv	s5,a0
8000662e:	dffb7b13          	andi	s6,s6,-513
80006632:	40ab8a33          	sub	s4,s7,a0
80006636:	854e                	mv	a0,s3
80006638:	85da                	mv	a1,s6
8000663a:	8652                	mv	a2,s4
8000663c:	3865                	jal	80005ef4 <__SEGGER_RTL_pre_padding>
8000663e:	000a8f63          	beqz	s5,8000665c <__SEGGER_RTL_vfprintf+0x684>
80006642:	8ba6                	mv	s7,s1
80006644:	9aa2                	add	s5,s5,s0
80006646:	00044583          	lbu	a1,0(s0)
8000664a:	00140493          	addi	s1,s0,1
8000664e:	854e                	mv	a0,s3
80006650:	faeff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006654:	8426                	mv	s0,s1
80006656:	ff5498e3          	bne	s1,s5,80006646 <__SEGGER_RTL_vfprintf+0x66e>
8000665a:	84de                	mv	s1,s7
8000665c:	010b7413          	andi	s0,s6,16
80006660:	a00404e3          	beqz	s0,80006068 <__SEGGER_RTL_vfprintf+0x90>
80006664:	02000593          	li	a1,32
80006668:	854e                	mv	a0,s3
8000666a:	8652                	mv	a2,s4
8000666c:	3891                	jal	80005ec0 <__SEGGER_RTL_print_padding>
8000666e:	baed                	j	80006068 <__SEGGER_RTL_vfprintf+0x90>
80006670:	20948553          	fmv.s	fa0,fs1
80006674:	c98ff0ef          	jal	80005b0c <__SEGGER_RTL_float32_isnormal>
80006678:	21398953          	fmv.s	fs2,fs3
8000667c:	c119                	beqz	a0,80006682 <__SEGGER_RTL_vfprintf+0x6aa>
8000667e:	20948953          	fmv.s	fs2,fs1
80006682:	21290553          	fmv.s	fa0,fs2
80006686:	41d020ef          	jal	800092a2 <__SEGGER_RTL_float32_signbit>
8000668a:	842a                	mv	s0,a0
8000668c:	212904d3          	fmv.s	fs1,fs2
80006690:	c119                	beqz	a0,80006696 <__SEGGER_RTL_vfprintf+0x6be>
80006692:	212914d3          	fneg.s	fs1,fs2
80006696:	08e8                	addi	a0,sp,92
80006698:	20948553          	fmv.s	fa0,fs1
8000669c:	c7aff0ef          	jal	80005b16 <frexpf>
800066a0:	4576                	lw	a0,92(sp)
800066a2:	00151593          	slli	a1,a0,0x1
800066a6:	952e                	add	a0,a0,a1
800066a8:	45e2                	lw	a1,24(sp)
800066aa:	02b51533          	mulh	a0,a0,a1
800066ae:	01f55593          	srli	a1,a0,0x1f
800066b2:	8509                	srai	a0,a0,0x2
800066b4:	952e                	add	a0,a0,a1
800066b6:	a13925d3          	feq.s	a1,fs2,fs3
800066ba:	ceaa                	sw	a0,92(sp)
800066bc:	0e059163          	bnez	a1,8000679e <__SEGGER_RTL_vfprintf+0x7c6>
800066c0:	0505                	addi	a0,a0,1
800066c2:	efeff0ef          	jal	80005dc0 <__SEGGER_RTL_pow10f>
800066c6:	a0951553          	flt.s	a0,fa0,fs1
800066ca:	c161                	beqz	a0,8000678a <__SEGGER_RTL_vfprintf+0x7b2>
800066cc:	4576                	lw	a0,92(sp)
800066ce:	00150593          	addi	a1,a0,1
800066d2:	ceae                	sw	a1,92(sp)
800066d4:	0509                	addi	a0,a0,2
800066d6:	b7f5                	j	800066c2 <__SEGGER_RTL_vfprintf+0x6ea>
800066d8:	4b01                	li	s6,0
800066da:	d636                	sw	a3,44(sp)
800066dc:	416a8533          	sub	a0,s5,s6
800066e0:	5ba2                	lw	s7,40(sp)
800066e2:	100bb593          	sltiu	a1,s7,256
800066e6:	001bb613          	seqz	a2,s7
800066ea:	15f9                	addi	a1,a1,-2
800066ec:	167d                	addi	a2,a2,-1
800066ee:	8df1                	and	a1,a1,a2
800066f0:	00a02633          	sgtz	a2,a0
800066f4:	40c004b3          	neg	s1,a2
800066f8:	8ce9                	and	s1,s1,a0
800066fa:	009b0533          	add	a0,s6,s1
800066fe:	5412                	lw	s0,36(sp)
80006700:	8c09                	sub	s0,s0,a0
80006702:	200a7513          	andi	a0,s4,512
80006706:	00b40ab3          	add	s5,s0,a1
8000670a:	05e00c13          	li	s8,94
8000670e:	e519                	bnez	a0,8000671c <__SEGGER_RTL_vfprintf+0x744>
80006710:	854e                	mv	a0,s3
80006712:	85d2                	mv	a1,s4
80006714:	8656                	mv	a2,s5
80006716:	fdeff0ef          	jal	80005ef4 <__SEGGER_RTL_pre_padding>
8000671a:	4a81                	li	s5,0
8000671c:	04510413          	addi	s0,sp,69
80006720:	10000513          	li	a0,256
80006724:	00abe863          	bltu	s7,a0,80006734 <__SEGGER_RTL_vfprintf+0x75c>
80006728:	008bd593          	srli	a1,s7,0x8
8000672c:	854e                	mv	a0,s3
8000672e:	ed0ff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006732:	a019                	j	80006738 <__SEGGER_RTL_vfprintf+0x760>
80006734:	000b8663          	beqz	s7,80006740 <__SEGGER_RTL_vfprintf+0x768>
80006738:	854e                	mv	a0,s3
8000673a:	85de                	mv	a1,s7
8000673c:	ec2ff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006740:	854e                	mv	a0,s3
80006742:	85d2                	mv	a1,s4
80006744:	8656                	mv	a2,s5
80006746:	faeff0ef          	jal	80005ef4 <__SEGGER_RTL_pre_padding>
8000674a:	03000593          	li	a1,48
8000674e:	854e                	mv	a0,s3
80006750:	8626                	mv	a2,s1
80006752:	f6eff0ef          	jal	80005ec0 <__SEGGER_RTL_print_padding>
80006756:	4b85                	li	s7,1
80006758:	01605d63          	blez	s6,80006772 <__SEGGER_RTL_vfprintf+0x79a>
8000675c:	84da                	mv	s1,s6
8000675e:	01640533          	add	a0,s0,s6
80006762:	00054583          	lbu	a1,0(a0)
80006766:	1b7d                	addi	s6,s6,-1
80006768:	854e                	mv	a0,s3
8000676a:	e94ff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
8000676e:	fe9be7e3          	bltu	s7,s1,8000675c <__SEGGER_RTL_vfprintf+0x784>
80006772:	010a7513          	andi	a0,s4,16
80006776:	54b2                	lw	s1,44(sp)
80006778:	8e0508e3          	beqz	a0,80006068 <__SEGGER_RTL_vfprintf+0x90>
8000677c:	02000593          	li	a1,32
80006780:	854e                	mv	a0,s3
80006782:	8656                	mv	a2,s5
80006784:	f3cff0ef          	jal	80005ec0 <__SEGGER_RTL_print_padding>
80006788:	b0c5                	j	80006068 <__SEGGER_RTL_vfprintf+0x90>
8000678a:	4576                	lw	a0,92(sp)
8000678c:	e34ff0ef          	jal	80005dc0 <__SEGGER_RTL_pow10f>
80006790:	a0a49553          	flt.s	a0,fs1,fa0
80006794:	c509                	beqz	a0,8000679e <__SEGGER_RTL_vfprintf+0x7c6>
80006796:	4576                	lw	a0,92(sp)
80006798:	157d                	addi	a0,a0,-1
8000679a:	ceaa                	sw	a0,92(sp)
8000679c:	bfc5                	j	8000678c <__SEGGER_RTL_vfprintf+0x7b4>
8000679e:	00143513          	seqz	a0,s0
800067a2:	157d                	addi	a0,a0,-1
800067a4:	06057593          	andi	a1,a0,96
800067a8:	4576                	lw	a0,92(sp)
800067aa:	00b4eb33          	or	s6,s1,a1
800067ae:	5582                	lw	a1,32(sp)
800067b0:	00bb7433          	and	s0,s6,a1
800067b4:	40000593          	li	a1,1024
800067b8:	02b40563          	beq	s0,a1,800067e2 <__SEGGER_RTL_vfprintf+0x80a>
800067bc:	5582                	lw	a1,32(sp)
800067be:	00b41763          	bne	s0,a1,800067cc <__SEGGER_RTL_vfprintf+0x7f4>
800067c2:	03555063          	bge	a0,s5,800067e2 <__SEGGER_RTL_vfprintf+0x80a>
800067c6:	55ed                	li	a1,-5
800067c8:	00a5dd63          	bge	a1,a0,800067e2 <__SEGGER_RTL_vfprintf+0x80a>
800067cc:	400b7593          	andi	a1,s6,1024
800067d0:	080b7693          	andi	a3,s6,128
800067d4:	d436                	sw	a3,40(sp)
800067d6:	cdc5                	beqz	a1,8000688e <__SEGGER_RTL_vfprintf+0x8b6>
800067d8:	45b9                	li	a1,14
800067da:	06a5dc63          	bge	a1,a0,80006852 <__SEGGER_RTL_vfprintf+0x87a>
800067de:	4a81                	li	s5,0
800067e0:	a07d                	j	8000688e <__SEGGER_RTL_vfprintf+0x8b6>
800067e2:	02600593          	li	a1,38
800067e6:	54b2                	lw	s1,44(sp)
800067e8:	00b51d63          	bne	a0,a1,80006802 <__SEGGER_RTL_vfprintf+0x82a>
800067ec:	1944f4d3          	fdiv.s	fs1,fs1,fs4
800067f0:	a839                	j	8000680e <__SEGGER_RTL_vfprintf+0x836>
800067f2:	86051be3          	bnez	a0,80006068 <__SEGGER_RTL_vfprintf+0x90>
800067f6:	a371                	j	80006d82 <__SEGGER_RTL_vfprintf+0xdaa>
800067f8:	0009a583          	lw	a1,0(s3)
800067fc:	00b50023          	sb	a1,0(a0)
80006800:	a0b1                	j	8000684c <__SEGGER_RTL_vfprintf+0x874>
80006802:	40a00533          	neg	a0,a0
80006806:	dbaff0ef          	jal	80005dc0 <__SEGGER_RTL_pow10f>
8000680a:	10a4f4d3          	fmul.s	fs1,fs1,fa0
8000680e:	a134a553          	feq.s	a0,fs1,fs3
80006812:	16051563          	bnez	a0,8000697c <__SEGGER_RTL_vfprintf+0x9a4>
80006816:	20948553          	fmv.s	fa0,fs1
8000681a:	ae8ff0ef          	jal	80005b02 <__SEGGER_RTL_float32_isinf>
8000681e:	12050a63          	beqz	a0,80006952 <__SEGGER_RTL_vfprintf+0x97a>
80006822:	a1349553          	flt.s	a0,fs1,fs3
80006826:	6589                	lui	a1,0x2
80006828:	00bb75b3          	and	a1,s6,a1
8000682c:	4e050163          	beqz	a0,80006d0e <__SEGGER_RTL_vfprintf+0xd36>
80006830:	8000a537          	lui	a0,0x8000a
80006834:	e9250513          	addi	a0,a0,-366 # 80009e92 <.L.str.2>
80006838:	4e058b63          	beqz	a1,80006d2e <__SEGGER_RTL_vfprintf+0xd56>
8000683c:	8000a537          	lui	a0,0x8000a
80006840:	e8d50513          	addi	a0,a0,-371 # 80009e8d <.L.str.1>
80006844:	a1ed                	j	80006d2e <__SEGGER_RTL_vfprintf+0xd56>
80006846:	c10c                	sw	a1,0(a0)
80006848:	00052223          	sw	zero,4(a0)
8000684c:	0491                	addi	s1,s1,4
8000684e:	81bff06f          	j	80006068 <__SEGGER_RTL_vfprintf+0x90>
80006852:	fff54593          	not	a1,a0
80006856:	95d6                	add	a1,a1,s5
80006858:	4641                	li	a2,16
8000685a:	8aae                	mv	s5,a1
8000685c:	00c5c363          	blt	a1,a2,80006862 <__SEGGER_RTL_vfprintf+0x88a>
80006860:	4ac1                	li	s5,16
80006862:	e695                	bnez	a3,8000688e <__SEGGER_RTL_vfprintf+0x8b6>
80006864:	c58d                	beqz	a1,8000688e <__SEGGER_RTL_vfprintf+0x8b6>
80006866:	8556                	mv	a0,s5
80006868:	d58ff0ef          	jal	80005dc0 <__SEGGER_RTL_pow10f>
8000686c:	10a4f7d3          	fmul.s	fa5,fs1,fa0
80006870:	0177f553          	fadd.s	fa0,fa5,fs7
80006874:	283020ef          	jal	800092f6 <floorf>
80006878:	208405d3          	fmv.s	fa1,fs0
8000687c:	ad0ff0ef          	jal	80005b4c <fmodf>
80006880:	a1352553          	feq.s	a0,fa0,fs3
80006884:	c501                	beqz	a0,8000688c <__SEGGER_RTL_vfprintf+0x8b4>
80006886:	1afd                	addi	s5,s5,-1
80006888:	fc0a9fe3          	bnez	s5,80006866 <__SEGGER_RTL_vfprintf+0x88e>
8000688c:	4576                	lw	a0,92(sp)
8000688e:	415005b3          	neg	a1,s5
80006892:	1541                	addi	a0,a0,-16
80006894:	00a5c363          	blt	a1,a0,8000689a <__SEGGER_RTL_vfprintf+0x8c2>
80006898:	852e                	mv	a0,a1
8000689a:	d26ff0ef          	jal	80005dc0 <__SEGGER_RTL_pow10f>
8000689e:	557d                	li	a0,-1
800068a0:	20b020ef          	jal	800092aa <ldexpf>
800068a4:	4576                	lw	a0,92(sp)
800068a6:	00a4f4d3          	fadd.s	fs1,fs1,fa0
800068aa:	0505                	addi	a0,a0,1
800068ac:	d14ff0ef          	jal	80005dc0 <__SEGGER_RTL_pow10f>
800068b0:	4576                	lw	a0,92(sp)
800068b2:	a09505d3          	fle.s	a1,fa0,fs1
800068b6:	8c5e                	mv	s8,s7
800068b8:	952e                	add	a0,a0,a1
800068ba:	02054563          	bltz	a0,800068e4 <__SEGGER_RTL_vfprintf+0x90c>
800068be:	45c5                	li	a1,17
800068c0:	02b56663          	bltu	a0,a1,800068ec <__SEGGER_RTL_vfprintf+0x914>
800068c4:	ff050593          	addi	a1,a0,-16
800068c8:	ceae                	sw	a1,92(sp)
800068ca:	40ad0533          	sub	a0,s10,a0
800068ce:	cf2ff0ef          	jal	80005dc0 <__SEGGER_RTL_pow10f>
800068d2:	10a4f553          	fmul.s	fa0,fs1,fa0
800068d6:	0e7020ef          	jal	800091bc <__fixunssfdi>
800068da:	842a                	mv	s0,a0
800068dc:	84ae                	mv	s1,a1
800068de:	213984d3          	fmv.s	fs1,fs3
800068e2:	a005                	j	80006902 <__SEGGER_RTL_vfprintf+0x92a>
800068e4:	4401                	li	s0,0
800068e6:	4481                	li	s1,0
800068e8:	ce82                	sw	zero,92(sp)
800068ea:	a821                	j	80006902 <__SEGGER_RTL_vfprintf+0x92a>
800068ec:	ce82                	sw	zero,92(sp)
800068ee:	20948553          	fmv.s	fa0,fs1
800068f2:	0cb020ef          	jal	800091bc <__fixunssfdi>
800068f6:	842a                	mv	s0,a0
800068f8:	84ae                	mv	s1,a1
800068fa:	868ff0ef          	jal	80005962 <__floatundisf>
800068fe:	08a4f4d3          	fsub.s	fs1,fs1,fa0
80006902:	4b81                	li	s7,0
80006904:	bffb7a13          	andi	s4,s6,-1025
80006908:	418a8533          	sub	a0,s5,s8
8000690c:	800035b7          	lui	a1,0x80003
80006910:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
80006914:	05a1                	addi	a1,a1,8
80006916:	56a2                	lw	a3,40(sp)
80006918:	41d0                	lw	a2,4(a1)
8000691a:	00c48563          	beq	s1,a2,80006924 <__SEGGER_RTL_vfprintf+0x94c>
8000691e:	00c4b633          	sltu	a2,s1,a2
80006922:	a021                	j	8000692a <__SEGGER_RTL_vfprintf+0x952>
80006924:	4190                	lw	a2,0(a1)
80006926:	00c43633          	sltu	a2,s0,a2
8000692a:	0505                	addi	a0,a0,1
8000692c:	0b85                	addi	s7,s7,1
8000692e:	05a1                	addi	a1,a1,8
80006930:	d665                	beqz	a2,80006918 <__SEGGER_RTL_vfprintf+0x940>
80006932:	45f6                	lw	a1,92(sp)
80006934:	00dae633          	or	a2,s5,a3
80006938:	060b7693          	andi	a3,s6,96
8000693c:	00163613          	seqz	a2,a2
80006940:	00d036b3          	snez	a3,a3
80006944:	fff6c693          	not	a3,a3
80006948:	9636                	add	a2,a2,a3
8000694a:	8e0d                	sub	a2,a2,a1
8000694c:	40a60c33          	sub	s8,a2,a0
80006950:	aa95                	j	80006ac4 <__SEGGER_RTL_vfprintf+0xaec>
80006952:	4576                	lw	a0,92(sp)
80006954:	a09405d3          	fle.s	a1,fs0,fs1
80006958:	c981                	beqz	a1,80006968 <__SEGGER_RTL_vfprintf+0x990>
8000695a:	1884f4d3          	fdiv.s	fs1,fs1,fs0
8000695e:	a09405d3          	fle.s	a1,fs0,fs1
80006962:	0505                	addi	a0,a0,1
80006964:	f9fd                	bnez	a1,8000695a <__SEGGER_RTL_vfprintf+0x982>
80006966:	ceaa                	sw	a0,92(sp)
80006968:	a15495d3          	flt.s	a1,fs1,fs5
8000696c:	c981                	beqz	a1,8000697c <__SEGGER_RTL_vfprintf+0x9a4>
8000696e:	1084f4d3          	fmul.s	fs1,fs1,fs0
80006972:	a15495d3          	flt.s	a1,fs1,fs5
80006976:	157d                	addi	a0,a0,-1
80006978:	f9fd                	bnez	a1,8000696e <__SEGGER_RTL_vfprintf+0x996>
8000697a:	ceaa                	sw	a0,92(sp)
8000697c:	001ab513          	seqz	a0,s5
80006980:	5582                	lw	a1,32(sp)
80006982:	8da1                	xor	a1,a1,s0
80006984:	0015b593          	seqz	a1,a1
80006988:	40ba8ab3          	sub	s5,s5,a1
8000698c:	157d                	addi	a0,a0,-1
8000698e:	01557a33          	and	s4,a0,s5
80006992:	41400533          	neg	a0,s4
80006996:	c2aff0ef          	jal	80005dc0 <__SEGGER_RTL_pow10f>
8000699a:	557d                	li	a0,-1
8000699c:	10f020ef          	jal	800092aa <ldexpf>
800069a0:	00a4f4d3          	fadd.s	fs1,fs1,fa0
800069a4:	a0940553          	fle.s	a0,fs0,fs1
800069a8:	c511                	beqz	a0,800069b4 <__SEGGER_RTL_vfprintf+0x9dc>
800069aa:	4576                	lw	a0,92(sp)
800069ac:	0505                	addi	a0,a0,1
800069ae:	ceaa                	sw	a0,92(sp)
800069b0:	1884f4d3          	fdiv.s	fs1,fs1,fs0
800069b4:	060a0363          	beqz	s4,80006a1a <__SEGGER_RTL_vfprintf+0xa42>
800069b8:	5502                	lw	a0,32(sp)
800069ba:	c8050513          	addi	a0,a0,-896
800069be:	00ab7533          	and	a0,s6,a0
800069c2:	45b2                	lw	a1,12(sp)
800069c4:	04b51c63          	bne	a0,a1,80006a1c <__SEGGER_RTL_vfprintf+0xa44>
800069c8:	4541                	li	a0,16
800069ca:	00aa4363          	blt	s4,a0,800069d0 <__SEGGER_RTL_vfprintf+0x9f8>
800069ce:	4a41                	li	s4,16
800069d0:	8552                	mv	a0,s4
800069d2:	beeff0ef          	jal	80005dc0 <__SEGGER_RTL_pow10f>
800069d6:	10a4f553          	fmul.s	fa0,fs1,fa0
800069da:	7e2020ef          	jal	800091bc <__fixunssfdi>
800069de:	84aa                	mv	s1,a0
800069e0:	8d4d                	or	a0,a0,a1
800069e2:	cd05                	beqz	a0,80006a1a <__SEGGER_RTL_vfprintf+0xa42>
800069e4:	842e                	mv	s0,a1
800069e6:	4629                	li	a2,10
800069e8:	8526                	mv	a0,s1
800069ea:	85a2                	mv	a1,s0
800069ec:	4681                	li	a3,0
800069ee:	181020ef          	jal	8000936e <__udivdi3>
800069f2:	03258633          	mul	a2,a1,s2
800069f6:	032536b3          	mulhu	a3,a0,s2
800069fa:	9636                	add	a2,a2,a3
800069fc:	032506b3          	mul	a3,a0,s2
80006a00:	8c11                	sub	s0,s0,a2
80006a02:	00d4b633          	sltu	a2,s1,a3
80006a06:	8c11                	sub	s0,s0,a2
80006a08:	8c95                	sub	s1,s1,a3
80006a0a:	8c45                	or	s0,s0,s1
80006a0c:	32041463          	bnez	s0,80006d34 <__SEGGER_RTL_vfprintf+0xd5c>
80006a10:	1a7d                	addi	s4,s4,-1
80006a12:	84aa                	mv	s1,a0
80006a14:	842e                	mv	s0,a1
80006a16:	fc0a18e3          	bnez	s4,800069e6 <__SEGGER_RTL_vfprintf+0xa0e>
80006a1a:	4a81                	li	s5,0
80006a1c:	080b7593          	andi	a1,s6,128
80006a20:	415b8633          	sub	a2,s7,s5
80006a24:	4576                	lw	a0,92(sp)
80006a26:	00bae5b3          	or	a1,s5,a1
80006a2a:	00b035b3          	snez	a1,a1
80006a2e:	40b605b3          	sub	a1,a2,a1
80006a32:	013b1613          	slli	a2,s6,0x13
80006a36:	15ed                	addi	a1,a1,-5
80006a38:	00064463          	bltz	a2,80006a40 <__SEGGER_RTL_vfprintf+0xa68>
80006a3c:	4b85                	li	s7,1
80006a3e:	a881                	j	80006a8e <__SEGGER_RTL_vfprintf+0xab6>
80006a40:	4622                	lw	a2,8(sp)
80006a42:	02c51633          	mulh	a2,a0,a2
80006a46:	01f65693          	srli	a3,a2,0x1f
80006a4a:	9636                	add	a2,a2,a3
80006a4c:	00161693          	slli	a3,a2,0x1
80006a50:	40c50633          	sub	a2,a0,a2
80006a54:	8e15                	sub	a2,a2,a3
80006a56:	0609                	addi	a2,a2,2
80006a58:	060a                	slli	a2,a2,0x2
80006a5a:	bc818693          	addi	a3,gp,-1080 # 80003460 <.LJTI0_3>
80006a5e:	9636                	add	a2,a2,a3
80006a60:	4218                	lw	a4,0(a2)
80006a62:	4609                	li	a2,2
80006a64:	56fd                	li	a3,-1
80006a66:	4b85                	li	s7,1
80006a68:	208407d3          	fmv.s	fa5,fs0
80006a6c:	8702                	jr	a4
80006a6e:	460d                	li	a2,3
80006a70:	56f9                	li	a3,-2
80006a72:	216b07d3          	fmv.s	fa5,fs6
80006a76:	10f4f4d3          	fmul.s	fs1,fs1,fa5
80006a7a:	9536                	add	a0,a0,a3
80006a7c:	ceaa                	sw	a0,92(sp)
80006a7e:	95b6                	add	a1,a1,a3
80006a80:	8bb2                	mv	s7,a2
80006a82:	01502633          	sgtz	a2,s5
80006a86:	40c00633          	neg	a2,a2
80006a8a:	01567ab3          	and	s5,a2,s5
80006a8e:	4652                	lw	a2,20(sp)
80006a90:	00cb7a33          	and	s4,s6,a2
80006a94:	060b7613          	andi	a2,s6,96
80006a98:	00c03633          	snez	a2,a2
80006a9c:	40c58433          	sub	s0,a1,a2
80006aa0:	9f2ff0ef          	jal	80005c92 <abs>
80006aa4:	06452513          	slti	a0,a0,100
80006aa8:	00154513          	xori	a0,a0,1
80006aac:	40a40c33          	sub	s8,s0,a0
80006ab0:	20948553          	fmv.s	fa0,fs1
80006ab4:	708020ef          	jal	800091bc <__fixunssfdi>
80006ab8:	842a                	mv	s0,a0
80006aba:	84ae                	mv	s1,a1
80006abc:	ea7fe0ef          	jal	80005962 <__floatundisf>
80006ac0:	08a4f4d3          	fsub.s	fs1,fs1,fa0
80006ac4:	01802533          	sgtz	a0,s8
80006ac8:	40a00533          	neg	a0,a0
80006acc:	210a7593          	andi	a1,s4,528
80006ad0:	01857b33          	and	s6,a0,s8
80006ad4:	e999                	bnez	a1,80006aea <__SEGGER_RTL_vfprintf+0xb12>
80006ad6:	01805a63          	blez	s8,80006aea <__SEGGER_RTL_vfprintf+0xb12>
80006ada:	1b7d                	addi	s6,s6,-1
80006adc:	02000593          	li	a1,32
80006ae0:	854e                	mv	a0,s3
80006ae2:	b1cff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006ae6:	fe0b1ae3          	bnez	s6,80006ada <__SEGGER_RTL_vfprintf+0xb02>
80006aea:	05e00c13          	li	s8,94
80006aee:	020a7593          	andi	a1,s4,32
80006af2:	040a7513          	andi	a0,s4,64
80006af6:	e589                	bnez	a1,80006b00 <__SEGGER_RTL_vfprintf+0xb28>
80006af8:	cd09                	beqz	a0,80006b12 <__SEGGER_RTL_vfprintf+0xb3a>
80006afa:	02000593          	li	a1,32
80006afe:	a039                	j	80006b0c <__SEGGER_RTL_vfprintf+0xb34>
80006b00:	c501                	beqz	a0,80006b08 <__SEGGER_RTL_vfprintf+0xb30>
80006b02:	02d00593          	li	a1,45
80006b06:	a019                	j	80006b0c <__SEGGER_RTL_vfprintf+0xb34>
80006b08:	02b00593          	li	a1,43
80006b0c:	854e                	mv	a0,s3
80006b0e:	af0ff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006b12:	010a7513          	andi	a0,s4,16
80006b16:	e919                	bnez	a0,80006b2c <__SEGGER_RTL_vfprintf+0xb54>
80006b18:	000b0a63          	beqz	s6,80006b2c <__SEGGER_RTL_vfprintf+0xb54>
80006b1c:	1b7d                	addi	s6,s6,-1
80006b1e:	03000593          	li	a1,48
80006b22:	854e                	mv	a0,s3
80006b24:	adaff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006b28:	fe0b1ae3          	bnez	s6,80006b1c <__SEGGER_RTL_vfprintf+0xb44>
80006b2c:	1bfd                	addi	s7,s7,-1
80006b2e:	003b9513          	slli	a0,s7,0x3
80006b32:	800035b7          	lui	a1,0x80003
80006b36:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
80006b3a:	95aa                	add	a1,a1,a0
80006b3c:	41c8                	lw	a0,4(a1)
80006b3e:	418c                	lw	a1,0(a1)
80006b40:	02a48863          	beq	s1,a0,80006b70 <__SEGGER_RTL_vfprintf+0xb98>
80006b44:	00a4b633          	sltu	a2,s1,a0
80006b48:	e61d                	bnez	a2,80006b76 <__SEGGER_RTL_vfprintf+0xb9e>
80006b4a:	03000613          	li	a2,48
80006b4e:	00b436b3          	sltu	a3,s0,a1
80006b52:	8c89                	sub	s1,s1,a0
80006b54:	8c95                	sub	s1,s1,a3
80006b56:	8c0d                	sub	s0,s0,a1
80006b58:	00a48563          	beq	s1,a0,80006b62 <__SEGGER_RTL_vfprintf+0xb8a>
80006b5c:	00a4b6b3          	sltu	a3,s1,a0
80006b60:	a019                	j	80006b66 <__SEGGER_RTL_vfprintf+0xb8e>
80006b62:	00b436b3          	sltu	a3,s0,a1
80006b66:	0605                	addi	a2,a2,1
80006b68:	d2fd                	beqz	a3,80006b4e <__SEGGER_RTL_vfprintf+0xb76>
80006b6a:	0ff67593          	zext.b	a1,a2
80006b6e:	a031                	j	80006b7a <__SEGGER_RTL_vfprintf+0xba2>
80006b70:	00b43633          	sltu	a2,s0,a1
80006b74:	da79                	beqz	a2,80006b4a <__SEGGER_RTL_vfprintf+0xb72>
80006b76:	03000593          	li	a1,48
80006b7a:	854e                	mv	a0,s3
80006b7c:	a82ff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006b80:	fa0b96e3          	bnez	s7,80006b2c <__SEGGER_RTL_vfprintf+0xb54>
80006b84:	5502                	lw	a0,32(sp)
80006b86:	c0050513          	addi	a0,a0,-1024
80006b8a:	00aa7433          	and	s0,s4,a0
80006b8e:	cc01                	beqz	s0,80006ba6 <__SEGGER_RTL_vfprintf+0xbce>
80006b90:	4576                	lw	a0,92(sp)
80006b92:	00a05a63          	blez	a0,80006ba6 <__SEGGER_RTL_vfprintf+0xbce>
80006b96:	157d                	addi	a0,a0,-1
80006b98:	ceaa                	sw	a0,92(sp)
80006b9a:	03000593          	li	a1,48
80006b9e:	854e                	mv	a0,s3
80006ba0:	a5eff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006ba4:	b7f5                	j	80006b90 <__SEGGER_RTL_vfprintf+0xbb8>
80006ba6:	080a7513          	andi	a0,s4,128
80006baa:	00aae533          	or	a0,s5,a0
80006bae:	54b2                	lw	s1,44(sp)
80006bb0:	cd55                	beqz	a0,80006c6c <__SEGGER_RTL_vfprintf+0xc94>
80006bb2:	02e00593          	li	a1,46
80006bb6:	854e                	mv	a0,s3
80006bb8:	a46ff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006bbc:	45c1                	li	a1,16
80006bbe:	8556                	mv	a0,s5
80006bc0:	00bac363          	blt	s5,a1,80006bc6 <__SEGGER_RTL_vfprintf+0xbee>
80006bc4:	4541                	li	a0,16
80006bc6:	00a025b3          	sgtz	a1,a0
80006bca:	4676                	lw	a2,92(sp)
80006bcc:	40b005b3          	neg	a1,a1
80006bd0:	00a5fbb3          	and	s7,a1,a0
80006bd4:	00143513          	seqz	a0,s0
80006bd8:	157d                	addi	a0,a0,-1
80006bda:	8d71                	and	a0,a0,a2
80006bdc:	40ab8533          	sub	a0,s7,a0
80006be0:	9e0ff0ef          	jal	80005dc0 <__SEGGER_RTL_pow10f>
80006be4:	07505563          	blez	s5,80006c4e <__SEGGER_RTL_vfprintf+0xc76>
80006be8:	10a4f553          	fmul.s	fa0,fs1,fa0
80006bec:	5d0020ef          	jal	800091bc <__fixunssfdi>
80006bf0:	842a                	mv	s0,a0
80006bf2:	84ae                	mv	s1,a1
80006bf4:	8c5e                	mv	s8,s7
80006bf6:	1c7d                	addi	s8,s8,-1
80006bf8:	003c1513          	slli	a0,s8,0x3
80006bfc:	800035b7          	lui	a1,0x80003
80006c00:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
80006c04:	95aa                	add	a1,a1,a0
80006c06:	41c8                	lw	a0,4(a1)
80006c08:	418c                	lw	a1,0(a1)
80006c0a:	02a48863          	beq	s1,a0,80006c3a <__SEGGER_RTL_vfprintf+0xc62>
80006c0e:	00a4b633          	sltu	a2,s1,a0
80006c12:	e61d                	bnez	a2,80006c40 <__SEGGER_RTL_vfprintf+0xc68>
80006c14:	03000613          	li	a2,48
80006c18:	00b436b3          	sltu	a3,s0,a1
80006c1c:	8c89                	sub	s1,s1,a0
80006c1e:	8c95                	sub	s1,s1,a3
80006c20:	8c0d                	sub	s0,s0,a1
80006c22:	00a48563          	beq	s1,a0,80006c2c <__SEGGER_RTL_vfprintf+0xc54>
80006c26:	00a4b6b3          	sltu	a3,s1,a0
80006c2a:	a019                	j	80006c30 <__SEGGER_RTL_vfprintf+0xc58>
80006c2c:	00b436b3          	sltu	a3,s0,a1
80006c30:	0605                	addi	a2,a2,1
80006c32:	d2fd                	beqz	a3,80006c18 <__SEGGER_RTL_vfprintf+0xc40>
80006c34:	0ff67593          	zext.b	a1,a2
80006c38:	a031                	j	80006c44 <__SEGGER_RTL_vfprintf+0xc6c>
80006c3a:	00b43633          	sltu	a2,s0,a1
80006c3e:	da79                	beqz	a2,80006c14 <__SEGGER_RTL_vfprintf+0xc3c>
80006c40:	03000593          	li	a1,48
80006c44:	854e                	mv	a0,s3
80006c46:	9b8ff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006c4a:	fa0c16e3          	bnez	s8,80006bf6 <__SEGGER_RTL_vfprintf+0xc1e>
80006c4e:	417a8533          	sub	a0,s5,s7
80006c52:	05e00c13          	li	s8,94
80006c56:	54b2                	lw	s1,44(sp)
80006c58:	c911                	beqz	a0,80006c6c <__SEGGER_RTL_vfprintf+0xc94>
80006c5a:	415b8433          	sub	s0,s7,s5
80006c5e:	03000593          	li	a1,48
80006c62:	854e                	mv	a0,s3
80006c64:	99aff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006c68:	0405                	addi	s0,s0,1
80006c6a:	f875                	bnez	s0,80006c5e <__SEGGER_RTL_vfprintf+0xc86>
80006c6c:	400a7513          	andi	a0,s4,1024
80006c70:	c579                	beqz	a0,80006d3e <__SEGGER_RTL_vfprintf+0xd66>
80006c72:	0a4a                	slli	s4,s4,0x12
80006c74:	41fa5513          	srai	a0,s4,0x1f
80006c78:	9901                	andi	a0,a0,-32
80006c7a:	06550593          	addi	a1,a0,101
80006c7e:	854e                	mv	a0,s3
80006c80:	97eff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006c84:	4576                	lw	a0,92(sp)
80006c86:	00054963          	bltz	a0,80006c98 <__SEGGER_RTL_vfprintf+0xcc0>
80006c8a:	02b00593          	li	a1,43
80006c8e:	854e                	mv	a0,s3
80006c90:	96eff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006c94:	4576                	lw	a0,92(sp)
80006c96:	a811                	j	80006caa <__SEGGER_RTL_vfprintf+0xcd2>
80006c98:	02d00593          	li	a1,45
80006c9c:	854e                	mv	a0,s3
80006c9e:	960ff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006ca2:	4576                	lw	a0,92(sp)
80006ca4:	40a00533          	neg	a0,a0
80006ca8:	ceaa                	sw	a0,92(sp)
80006caa:	06400493          	li	s1,100
80006cae:	02954663          	blt	a0,s1,80006cda <__SEGGER_RTL_vfprintf+0xd02>
80006cb2:	4442                	lw	s0,16(sp)
80006cb4:	02853533          	mulhu	a0,a0,s0
80006cb8:	8115                	srli	a0,a0,0x5
80006cba:	03050593          	addi	a1,a0,48
80006cbe:	854e                	mv	a0,s3
80006cc0:	93eff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006cc4:	4576                	lw	a0,92(sp)
80006cc6:	028515b3          	mulh	a1,a0,s0
80006cca:	01f5d613          	srli	a2,a1,0x1f
80006cce:	8595                	srai	a1,a1,0x5
80006cd0:	95b2                	add	a1,a1,a2
80006cd2:	029585b3          	mul	a1,a1,s1
80006cd6:	8d0d                	sub	a0,a0,a1
80006cd8:	ceaa                	sw	a0,92(sp)
80006cda:	54b2                	lw	s1,44(sp)
80006cdc:	4462                	lw	s0,24(sp)
80006cde:	02851533          	mulh	a0,a0,s0
80006ce2:	01f55593          	srli	a1,a0,0x1f
80006ce6:	8509                	srai	a0,a0,0x2
80006ce8:	952e                	add	a0,a0,a1
80006cea:	03050593          	addi	a1,a0,48
80006cee:	854e                	mv	a0,s3
80006cf0:	90eff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006cf4:	4576                	lw	a0,92(sp)
80006cf6:	028515b3          	mulh	a1,a0,s0
80006cfa:	01f5d613          	srli	a2,a1,0x1f
80006cfe:	8589                	srai	a1,a1,0x2
80006d00:	95b2                	add	a1,a1,a2
80006d02:	032585b3          	mul	a1,a1,s2
80006d06:	8d0d                	sub	a0,a0,a1
80006d08:	03050593          	addi	a1,a0,48
80006d0c:	a035                	j	80006d38 <__SEGGER_RTL_vfprintf+0xd60>
80006d0e:	c591                	beqz	a1,80006d1a <__SEGGER_RTL_vfprintf+0xd42>
80006d10:	8000a5b7          	lui	a1,0x8000a
80006d14:	e9758593          	addi	a1,a1,-361 # 80009e97 <.L.str.3>
80006d18:	a029                	j	80006d22 <__SEGGER_RTL_vfprintf+0xd4a>
80006d1a:	8000a5b7          	lui	a1,0x8000a
80006d1e:	e9c58593          	addi	a1,a1,-356 # 80009e9c <.L.str.4>
80006d22:	00158513          	addi	a0,a1,1
80006d26:	020b7613          	andi	a2,s6,32
80006d2a:	c211                	beqz	a2,80006d2e <__SEGGER_RTL_vfprintf+0xd56>
80006d2c:	852e                	mv	a0,a1
80006d2e:	effb7b13          	andi	s6,s6,-257
80006d32:	b8f1                	j	8000660e <__SEGGER_RTL_vfprintf+0x636>
80006d34:	8ad2                	mv	s5,s4
80006d36:	b1dd                	j	80006a1c <__SEGGER_RTL_vfprintf+0xa44>
80006d38:	854e                	mv	a0,s3
80006d3a:	8c4ff0ef          	jal	80005dfe <__SEGGER_RTL_putc>
80006d3e:	b20b0563          	beqz	s6,80006068 <__SEGGER_RTL_vfprintf+0x90>
80006d42:	1b7d                	addi	s6,s6,-1
80006d44:	02000593          	li	a1,32
80006d48:	bfc5                	j	80006d38 <__SEGGER_RTL_vfprintf+0xd60>
80006d4a:	00c9a503          	lw	a0,12(s3)
80006d4e:	c911                	beqz	a0,80006d62 <__SEGGER_RTL_vfprintf+0xd8a>
80006d50:	0009a583          	lw	a1,0(s3)
80006d54:	0049a603          	lw	a2,4(s3)
80006d58:	00c5f563          	bgeu	a1,a2,80006d62 <__SEGGER_RTL_vfprintf+0xd8a>
80006d5c:	952e                	add	a0,a0,a1
80006d5e:	00050023          	sb	zero,0(a0)
80006d62:	854e                	mv	a0,s3
80006d64:	93aff0ef          	jal	80005e9e <__SEGGER_RTL_prin_flush>
80006d68:	0009a503          	lw	a0,0(s3)
80006d6c:	7476                	flw	fs0,124(sp)
80006d6e:	74e6                	flw	fs1,120(sp)
80006d70:	7956                	flw	fs2,116(sp)
80006d72:	79c6                	flw	fs3,112(sp)
80006d74:	7a36                	flw	fs4,108(sp)
80006d76:	7aa6                	flw	fs5,104(sp)
80006d78:	7b16                	flw	fs6,100(sp)
80006d7a:	7b86                	flw	fs7,96(sp)
80006d7c:	6109                	addi	sp,sp,128
80006d7e:	3220206f          	j	800090a0 <__riscv_restore_12>
80006d82:	854e                	mv	a0,s3
80006d84:	91aff0ef          	jal	80005e9e <__SEGGER_RTL_prin_flush>
80006d88:	557d                	li	a0,-1
80006d8a:	b7cd                	j	80006d6c <__SEGGER_RTL_vfprintf+0xd94>

Disassembly of section .segger.init.__SEGGER_init_heap:

80006d8c <__SEGGER_init_heap>:
80006d8c:	00200537          	lui	a0,0x200
80006d90:	24850513          	addi	a0,a0,584 # 200248 <__heap_start__>

80006d94 <.Lpcrel_hi1>:
80006d94:	002045b7          	lui	a1,0x204
80006d98:	24858593          	addi	a1,a1,584 # 204248 <__heap_end__>
80006d9c:	8d89                	sub	a1,a1,a0
80006d9e:	a009                	j	80006da0 <__SEGGER_RTL_init_heap>

Disassembly of section .text.libc.__SEGGER_RTL_init_heap:

80006da0 <__SEGGER_RTL_init_heap>:
80006da0:	4621                	li	a2,8
80006da2:	00c5e963          	bltu	a1,a2,80006db4 <__SEGGER_RTL_init_heap+0x14>
80006da6:	01200637          	lui	a2,0x1200
80006daa:	02a62a23          	sw	a0,52(a2) # 1200034 <__SEGGER_RTL_heap_globals.0>
80006dae:	00052023          	sw	zero,0(a0)
80006db2:	c14c                	sw	a1,4(a0)
80006db4:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_toupper:

80006db6 <__SEGGER_RTL_ascii_toupper>:
80006db6:	f9f50593          	addi	a1,a0,-97
80006dba:	01a5b593          	sltiu	a1,a1,26
80006dbe:	40b005b3          	neg	a1,a1
80006dc2:	9981                	andi	a1,a1,-32
80006dc4:	952e                	add	a0,a0,a1
80006dc6:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_tolower:

80006dc8 <__SEGGER_RTL_ascii_tolower>:
80006dc8:	fbf50593          	addi	a1,a0,-65
80006dcc:	01a5b593          	sltiu	a1,a1,26
80006dd0:	0596                	slli	a1,a1,0x5
80006dd2:	8d4d                	or	a0,a0,a1
80006dd4:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_towupper:

80006dd6 <__SEGGER_RTL_ascii_towupper>:
80006dd6:	f9f50593          	addi	a1,a0,-97
80006dda:	01a5b593          	sltiu	a1,a1,26
80006dde:	40b005b3          	neg	a1,a1
80006de2:	9981                	andi	a1,a1,-32
80006de4:	952e                	add	a0,a0,a1
80006de6:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_towlower:

80006de8 <__SEGGER_RTL_ascii_towlower>:
80006de8:	fbf50593          	addi	a1,a0,-65
80006dec:	01a5b593          	sltiu	a1,a1,26
80006df0:	0596                	slli	a1,a1,0x5
80006df2:	8d4d                	or	a0,a0,a1
80006df4:	8082                	ret

Disassembly of section .text.pwmv2_get_default_config:

80006df6 <pwmv2_get_default_config>:
{
80006df6:	7179                	addi	sp,sp,-48
80006df8:	c62a                	sw	a0,12(sp)
    *config = (pwmv2_config_t){0};
80006dfa:	47b2                	lw	a5,12(sp)
80006dfc:	0007a023          	sw	zero,0(a5)
80006e00:	0007a223          	sw	zero,4(a5)
80006e04:	0007a423          	sw	zero,8(a5)
80006e08:	0007a623          	sw	zero,12(a5)
80006e0c:	0007a823          	sw	zero,16(a5)
80006e10:	0007aa23          	sw	zero,20(a5)
80006e14:	0007ac23          	sw	zero,24(a5)
}
80006e18:	0001                	nop
80006e1a:	6145                	addi	sp,sp,48
80006e1c:	8082                	ret

Disassembly of section .text.pwmv2_issue_shadow_register_lock_event:

80006e1e <pwmv2_issue_shadow_register_lock_event>:
{
80006e1e:	1141                	addi	sp,sp,-16
80006e20:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
80006e22:	47b2                	lw	a5,12(sp)
80006e24:	5ff8                	lw	a4,124(a5)
80006e26:	800007b7          	lui	a5,0x80000
80006e2a:	8f5d                	or	a4,a4,a5
80006e2c:	47b2                	lw	a5,12(sp)
80006e2e:	dff8                	sw	a4,124(a5)
}
80006e30:	0001                	nop
80006e32:	0141                	addi	sp,sp,16
80006e34:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_lock:

80006e36 <pwmv2_shadow_register_lock>:
{
80006e36:	1141                	addi	sp,sp,-16
80006e38:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
80006e3a:	47b2                	lw	a5,12(sp)
80006e3c:	5ff8                	lw	a4,124(a5)
80006e3e:	800007b7          	lui	a5,0x80000
80006e42:	8f5d                	or	a4,a4,a5
80006e44:	47b2                	lw	a5,12(sp)
80006e46:	dff8                	sw	a4,124(a5)
}
80006e48:	0001                	nop
80006e4a:	0141                	addi	sp,sp,16
80006e4c:	8082                	ret

Disassembly of section .text.pwmv2_enable_multi_counter_sync:

80006e4e <pwmv2_enable_multi_counter_sync>:
{
80006e4e:	1141                	addi	sp,sp,-16
80006e50:	c62a                	sw	a0,12(sp)
80006e52:	87ae                	mv	a5,a1
80006e54:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG &= ~(PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET(mask));
80006e58:	47b2                	lw	a5,12(sp)
80006e5a:	5407a703          	lw	a4,1344(a5) # 80000540 <__NOR_CFG_OPTION_segment_used_end__+0x130>
80006e5e:	00b14783          	lbu	a5,11(sp)
80006e62:	8bbd                	andi	a5,a5,15
80006e64:	fff7c793          	not	a5,a5
80006e68:	8f7d                	and	a4,a4,a5
80006e6a:	47b2                	lw	a5,12(sp)
80006e6c:	54e7a023          	sw	a4,1344(a5)
    fencerw();
80006e70:	0330000f          	fence	rw,rw
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET(mask);
80006e74:	47b2                	lw	a5,12(sp)
80006e76:	5407a703          	lw	a4,1344(a5)
80006e7a:	00b14783          	lbu	a5,11(sp)
80006e7e:	8bbd                	andi	a5,a5,15
80006e80:	8f5d                	or	a4,a4,a5
80006e82:	47b2                	lw	a5,12(sp)
80006e84:	54e7a023          	sw	a4,1344(a5)
}
80006e88:	0001                	nop
80006e8a:	0141                	addi	sp,sp,16
80006e8c:	8082                	ret

Disassembly of section .text.pwmv2_start_pwm_output_sync:

80006e8e <pwmv2_start_pwm_output_sync>:
{
80006e8e:	1141                	addi	sp,sp,-16
80006e90:	c62a                	sw	a0,12(sp)
80006e92:	87ae                	mv	a5,a1
80006e94:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_CNT_SW_START_SET(mask);
80006e98:	47b2                	lw	a5,12(sp)
80006e9a:	5407a703          	lw	a4,1344(a5)
80006e9e:	00b14783          	lbu	a5,11(sp)
80006ea2:	01079693          	slli	a3,a5,0x10
80006ea6:	000f07b7          	lui	a5,0xf0
80006eaa:	8ff5                	and	a5,a5,a3
80006eac:	8f5d                	or	a4,a4,a5
80006eae:	47b2                	lw	a5,12(sp)
80006eb0:	54e7a023          	sw	a4,1344(a5) # f0540 <__AXI_SRAM_segment_size__+0x70540>
}
80006eb4:	0001                	nop
80006eb6:	0141                	addi	sp,sp,16
80006eb8:	8082                	ret

Disassembly of section .text.pwmv2_set_shadow_val:

80006eba <pwmv2_set_shadow_val>:
{
80006eba:	1141                	addi	sp,sp,-16
80006ebc:	c62a                	sw	a0,12(sp)
80006ebe:	87ae                	mv	a5,a1
80006ec0:	c232                	sw	a2,4(sp)
80006ec2:	00f105a3          	sb	a5,11(sp)
80006ec6:	87b6                	mv	a5,a3
80006ec8:	00f10523          	sb	a5,10(sp)
80006ecc:	87ba                	mv	a5,a4
80006ece:	00f104a3          	sb	a5,9(sp)
    pwm_x->SHADOW_VAL[index] = PWMV2_SHADOW_VAL_VALUE_SET(((value << 8) | (enable_half_cycle << 7) | (high_resolution_tick)));
80006ed2:	4792                	lw	a5,4(sp)
80006ed4:	00879713          	slli	a4,a5,0x8
80006ed8:	00914783          	lbu	a5,9(sp)
80006edc:	079e                	slli	a5,a5,0x7
80006ede:	00f766b3          	or	a3,a4,a5
80006ee2:	00a14703          	lbu	a4,10(sp)
80006ee6:	00b14783          	lbu	a5,11(sp)
80006eea:	8f55                	or	a4,a4,a3
80006eec:	46b2                	lw	a3,12(sp)
80006eee:	078a                	slli	a5,a5,0x2
80006ef0:	97b6                	add	a5,a5,a3
80006ef2:	c798                	sw	a4,8(a5)
}
80006ef4:	0001                	nop
80006ef6:	0141                	addi	sp,sp,16
80006ef8:	8082                	ret

Disassembly of section .text.pwmv2_set_reload_update_time:

80006efa <pwmv2_set_reload_update_time>:
{
80006efa:	1141                	addi	sp,sp,-16
80006efc:	c62a                	sw	a0,12(sp)
80006efe:	87ae                	mv	a5,a1
80006f00:	8732                	mv	a4,a2
80006f02:	00f105a3          	sb	a5,11(sp)
80006f06:	87ba                	mv	a5,a4
80006f08:	00f10523          	sb	a5,10(sp)
    pwm_x->CNT[counter].CFG0 = (pwm_x->CNT[counter].CFG0 & ~(PWMV2_CNT_CFG0_RLD_UPDATE_TIME_MASK)) | PWMV2_CNT_CFG0_RLD_UPDATE_TIME_SET(update);
80006f0c:	00b14783          	lbu	a5,11(sp)
80006f10:	4732                	lw	a4,12(sp)
80006f12:	05078793          	addi	a5,a5,80
80006f16:	0792                	slli	a5,a5,0x4
80006f18:	97ba                	add	a5,a5,a4
80006f1a:	439c                	lw	a5,0(a5)
80006f1c:	cff7f693          	andi	a3,a5,-769
80006f20:	00a14783          	lbu	a5,10(sp)
80006f24:	07a2                	slli	a5,a5,0x8
80006f26:	3007f713          	andi	a4,a5,768
80006f2a:	00b14783          	lbu	a5,11(sp)
80006f2e:	8f55                	or	a4,a4,a3
80006f30:	46b2                	lw	a3,12(sp)
80006f32:	05078793          	addi	a5,a5,80
80006f36:	0792                	slli	a5,a5,0x4
80006f38:	97b6                	add	a5,a5,a3
80006f3a:	c398                	sw	a4,0(a5)
}
80006f3c:	0001                	nop
80006f3e:	0141                	addi	sp,sp,16
80006f40:	8082                	ret

Disassembly of section .text.pwmv2_reset_counter:

80006f42 <pwmv2_reset_counter>:
{
80006f42:	1141                	addi	sp,sp,-16
80006f44:	c62a                	sw	a0,12(sp)
80006f46:	87ae                	mv	a5,a1
80006f48:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_RESET_SET((1 << counter));
80006f4c:	47b2                	lw	a5,12(sp)
80006f4e:	5407a703          	lw	a4,1344(a5)
80006f52:	00b14783          	lbu	a5,11(sp)
80006f56:	4685                	li	a3,1
80006f58:	00f697b3          	sll	a5,a3,a5
80006f5c:	00879693          	slli	a3,a5,0x8
80006f60:	6785                	lui	a5,0x1
80006f62:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
80006f66:	8ff5                	and	a5,a5,a3
80006f68:	8f5d                	or	a4,a4,a5
80006f6a:	47b2                	lw	a5,12(sp)
80006f6c:	54e7a023          	sw	a4,1344(a5)
}
80006f70:	0001                	nop
80006f72:	0141                	addi	sp,sp,16
80006f74:	8082                	ret

Disassembly of section .text.hpm_adc_init_default_config:

80006f76 <hpm_adc_init_default_config>:
 *
 * @param[out] config A pointer to the configuration struct of "adc_config_t".
 *
 */
static inline void hpm_adc_init_default_config(adc_config_t *config)
{
80006f76:	1101                	addi	sp,sp,-32
80006f78:	ce06                	sw	ra,28(sp)
80006f7a:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80006f7c:	47b2                	lw	a5,12(sp)
80006f7e:	0007c703          	lbu	a4,0(a5)
80006f82:	4785                	li	a5,1
80006f84:	00f70d63          	beq	a4,a5,80006f9e <.L25>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        adc12_get_default_config(&config->config.adc12);
#endif
    } else if (config->module == adc_module_adc16) {
80006f88:	47b2                	lw	a5,12(sp)
80006f8a:	0007c703          	lbu	a4,0(a5)
80006f8e:	4789                	li	a5,2
80006f90:	00f71763          	bne	a4,a5,80006f9e <.L25>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        adc16_get_default_config(&config->config.adc16);
80006f94:	47b2                	lw	a5,12(sp)
80006f96:	07a1                	addi	a5,a5,8
80006f98:	853e                	mv	a0,a5
80006f9a:	d76fe0ef          	jal	80005510 <adc16_get_default_config>

80006f9e <.L25>:
#endif
    }
}
80006f9e:	0001                	nop
80006fa0:	40f2                	lw	ra,28(sp)
80006fa2:	6105                	addi	sp,sp,32
80006fa4:	8082                	ret

Disassembly of section .text.hpm_adc_init_channel_default_config:

80006fa6 <hpm_adc_init_channel_default_config>:
 *
 * @param[out] config A pointer to the configuration struct of "adc_channel_config_t".
 *
 */
static inline void hpm_adc_init_channel_default_config(adc_channel_config_t *config)
{
80006fa6:	1101                	addi	sp,sp,-32
80006fa8:	ce06                	sw	ra,28(sp)
80006faa:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80006fac:	47b2                	lw	a5,12(sp)
80006fae:	0007c703          	lbu	a4,0(a5)
80006fb2:	4785                	li	a5,1
80006fb4:	00f70d63          	beq	a4,a5,80006fce <.L28>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        adc12_get_channel_default_config(&config->config.adc12_ch);
#endif
    } else if (config->module == adc_module_adc16) {
80006fb8:	47b2                	lw	a5,12(sp)
80006fba:	0007c703          	lbu	a4,0(a5)
80006fbe:	4789                	li	a5,2
80006fc0:	00f71763          	bne	a4,a5,80006fce <.L28>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        adc16_get_channel_default_config(&config->config.adc16_ch);
80006fc4:	47b2                	lw	a5,12(sp)
80006fc6:	07a1                	addi	a5,a5,8
80006fc8:	853e                	mv	a0,a5
80006fca:	77a010ef          	jal	80008744 <adc16_get_channel_default_config>

80006fce <.L28>:
#endif
    }
}
80006fce:	0001                	nop
80006fd0:	40f2                	lw	ra,28(sp)
80006fd2:	6105                	addi	sp,sp,32
80006fd4:	8082                	ret

Disassembly of section .text.hpm_adc_init:

80006fd6 <hpm_adc_init>:
 * @param[in] config A pointer to the configuration struct of "adc_config_t".
 * @retval status_success Initialize an ADC instance successfully.
 * @retval status_invalid_argument Initialize an ADC instance unsuccessfully because of passing one or more invalid arguments.
 */
static inline hpm_stat_t hpm_adc_init(adc_config_t *config)
{
80006fd6:	1101                	addi	sp,sp,-32
80006fd8:	ce06                	sw	ra,28(sp)
80006fda:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80006fdc:	47b2                	lw	a5,12(sp)
80006fde:	0007c703          	lbu	a4,0(a5)
80006fe2:	4785                	li	a5,1
80006fe4:	00f71463          	bne	a4,a5,80006fec <.L30>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        return adc12_init(config->adc_base.adc12, &config->config.adc12);
#else
        return status_invalid_argument;
80006fe8:	4789                	li	a5,2
80006fea:	a015                	j	8000700e <.L31>

80006fec <.L30>:
#endif
    } else if (config->module == adc_module_adc16) {
80006fec:	47b2                	lw	a5,12(sp)
80006fee:	0007c703          	lbu	a4,0(a5)
80006ff2:	4789                	li	a5,2
80006ff4:	00f71c63          	bne	a4,a5,8000700c <.L32>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        return adc16_init(config->adc_base.adc16, &config->config.adc16);
80006ff8:	47b2                	lw	a5,12(sp)
80006ffa:	43d8                	lw	a4,4(a5)
80006ffc:	47b2                	lw	a5,12(sp)
80006ffe:	07a1                	addi	a5,a5,8
80007000:	85be                	mv	a1,a5
80007002:	853a                	mv	a0,a4
80007004:	2b9010ef          	jal	80008abc <adc16_init>
80007008:	87aa                	mv	a5,a0
8000700a:	a011                	j	8000700e <.L31>

8000700c <.L32>:
#else
        return status_invalid_argument;
#endif
    } else {
        return status_invalid_argument;
8000700c:	4789                	li	a5,2

8000700e <.L31>:
    }
}
8000700e:	853e                	mv	a0,a5
80007010:	40f2                	lw	ra,28(sp)
80007012:	6105                	addi	sp,sp,32
80007014:	8082                	ret

Disassembly of section .text.hpm_adc_channel_init:

80007016 <hpm_adc_channel_init>:
 * @param[in] config A pointer to the configuration struct of "adc_config_t".
 * @retval status_success Initialize an ADC instance successfully.
 * @retval status_invalid_argument Initialize an ADC instance unsuccessfully because of passing one or more invalid arguments.
 */
static inline hpm_stat_t hpm_adc_channel_init(adc_channel_config_t *config)
{
80007016:	1101                	addi	sp,sp,-32
80007018:	ce06                	sw	ra,28(sp)
8000701a:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
8000701c:	47b2                	lw	a5,12(sp)
8000701e:	0007c703          	lbu	a4,0(a5)
80007022:	4785                	li	a5,1
80007024:	00f71463          	bne	a4,a5,8000702c <.L34>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        return adc12_init_channel(config->adc_base.adc12, &config->config.adc12_ch);
#else
        return status_invalid_argument;
80007028:	4789                	li	a5,2
8000702a:	a015                	j	8000704e <.L35>

8000702c <.L34>:
#endif
    } else if (config->module == adc_module_adc16) {
8000702c:	47b2                	lw	a5,12(sp)
8000702e:	0007c703          	lbu	a4,0(a5)
80007032:	4789                	li	a5,2
80007034:	00f71c63          	bne	a4,a5,8000704c <.L36>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        return adc16_init_channel(config->adc_base.adc16, &config->config.adc16_ch);
80007038:	47b2                	lw	a5,12(sp)
8000703a:	43d8                	lw	a4,4(a5)
8000703c:	47b2                	lw	a5,12(sp)
8000703e:	07a1                	addi	a5,a5,8
80007040:	85be                	mv	a1,a5
80007042:	853a                	mv	a0,a4
80007044:	3bf010ef          	jal	80008c02 <adc16_init_channel>
80007048:	87aa                	mv	a5,a0
8000704a:	a011                	j	8000704e <.L35>

8000704c <.L36>:
#else
        return status_invalid_argument;
#endif
    } else {
        return status_invalid_argument;
8000704c:	4789                	li	a5,2

8000704e <.L35>:
    }
}
8000704e:	853e                	mv	a0,a5
80007050:	40f2                	lw	ra,28(sp)
80007052:	6105                	addi	sp,sp,32
80007054:	8082                	ret

Disassembly of section .text.hpm_adc_set_preempt_config:

80007056 <hpm_adc_set_preempt_config>:
 * @param[in] config a pointer to configuration struct of "adc_pmt_config_t".
 * @retval status_success Configure the preemption mode for an ADC instance successfully.
 * @retval status_invalid_argument Configure the preemption mode for an ADC instance unsuccessfully because of passing one or more invalid arguments.
 */
static inline hpm_stat_t hpm_adc_set_preempt_config(adc_pmt_config_t *config)
{
80007056:	1101                	addi	sp,sp,-32
80007058:	ce06                	sw	ra,28(sp)
8000705a:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
8000705c:	47b2                	lw	a5,12(sp)
8000705e:	0007c703          	lbu	a4,0(a5)
80007062:	4785                	li	a5,1
80007064:	00f71463          	bne	a4,a5,8000706c <.L38>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        return adc12_set_pmt_config(config->adc_base.adc12, &config->config.adc12);
#else
        return status_invalid_argument;
80007068:	4789                	li	a5,2
8000706a:	a015                	j	8000708e <.L39>

8000706c <.L38>:
#endif
    } else if (config->module == adc_module_adc16) {
8000706c:	47b2                	lw	a5,12(sp)
8000706e:	0007c703          	lbu	a4,0(a5)
80007072:	4789                	li	a5,2
80007074:	00f71c63          	bne	a4,a5,8000708c <.L40>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        return adc16_set_pmt_config(config->adc_base.adc16, &config->config.adc16);
80007078:	47b2                	lw	a5,12(sp)
8000707a:	43d8                	lw	a4,4(a5)
8000707c:	47b2                	lw	a5,12(sp)
8000707e:	07a1                	addi	a5,a5,8
80007080:	85be                	mv	a1,a5
80007082:	853a                	mv	a0,a4
80007084:	42b010ef          	jal	80008cae <adc16_set_pmt_config>
80007088:	87aa                	mv	a5,a0
8000708a:	a011                	j	8000708e <.L39>

8000708c <.L40>:
#else
        return status_invalid_argument;
#endif
    } else {
        return status_invalid_argument;
8000708c:	4789                	li	a5,2

8000708e <.L39>:
    }
}
8000708e:	853e                	mv	a0,a5
80007090:	40f2                	lw	ra,28(sp)
80007092:	6105                	addi	sp,sp,32
80007094:	8082                	ret

Disassembly of section .text.hpm_adc_init_pmt_dma:

80007096 <hpm_adc_init_pmt_dma>:
 *
 * @param[in] ptr An ADC peripheral base address.
 * @param[in] addr The start address of DMA write operation.
 */
static inline void hpm_adc_init_pmt_dma(adc_type *ptr, uint32_t addr)
{
80007096:	1101                	addi	sp,sp,-32
80007098:	ce06                	sw	ra,28(sp)
8000709a:	c62a                	sw	a0,12(sp)
8000709c:	c42e                	sw	a1,8(sp)
    if (ptr->module == adc_module_adc12) {
8000709e:	47b2                	lw	a5,12(sp)
800070a0:	0007c703          	lbu	a4,0(a5)
800070a4:	4785                	li	a5,1
800070a6:	00f70e63          	beq	a4,a5,800070c2 <.L43>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        adc12_init_pmt_dma(ptr->adc_base.adc12, addr);
#endif
    } else if (ptr->module == adc_module_adc16) {
800070aa:	47b2                	lw	a5,12(sp)
800070ac:	0007c703          	lbu	a4,0(a5)
800070b0:	4789                	li	a5,2
800070b2:	00f71863          	bne	a4,a5,800070c2 <.L43>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        adc16_init_pmt_dma(ptr->adc_base.adc16, addr);
800070b6:	47b2                	lw	a5,12(sp)
800070b8:	43dc                	lw	a5,4(a5)
800070ba:	45a2                	lw	a1,8(sp)
800070bc:	853e                	mv	a0,a5
800070be:	b99fc0ef          	jal	80003c56 <adc16_init_pmt_dma>

800070c2 <.L43>:
#endif
    }
}
800070c2:	0001                	nop
800070c4:	40f2                	lw	ra,28(sp)
800070c6:	6105                	addi	sp,sp,32
800070c8:	8082                	ret

Disassembly of section .text.qei_init:

800070ca <qei_init>:
{
800070ca:	1101                	addi	sp,sp,-32
800070cc:	ce06                	sw	ra,28(sp)
    qeiv2_mode_config_t mode_config = {0};
800070ce:	c002                	sw	zero,0(sp)
800070d0:	c202                	sw	zero,4(sp)
800070d2:	c402                	sw	zero,8(sp)
800070d4:	c602                	sw	zero,12(sp)
    init_qei_trgm_pins();
800070d6:	323000ef          	jal	80007bf8 <init_qei_trgm_pins>
    qeiv2_config_filter(BLDC_MOTOR_QEI_BASE, qeiv2_filter_phase_a, false, qeiv2_filter_mode_delay, true, 100);
800070da:	06400793          	li	a5,100
800070de:	4705                	li	a4,1
800070e0:	4695                	li	a3,5
800070e2:	4601                	li	a2,0
800070e4:	4581                	li	a1,0
800070e6:	f0400537          	lui	a0,0xf0400
800070ea:	ea8fe0ef          	jal	80005792 <qeiv2_config_filter>
    qeiv2_config_filter(BLDC_MOTOR_QEI_BASE, qeiv2_filter_phase_b, false, qeiv2_filter_mode_delay, true, 100);
800070ee:	06400793          	li	a5,100
800070f2:	4705                	li	a4,1
800070f4:	4695                	li	a3,5
800070f6:	4601                	li	a2,0
800070f8:	4585                	li	a1,1
800070fa:	f0400537          	lui	a0,0xf0400
800070fe:	e94fe0ef          	jal	80005792 <qeiv2_config_filter>
    mode_config.work_mode = qeiv2_work_mode_abz;
80007102:	00010023          	sb	zero,0(sp)
    mode_config.spd_tmr_content_sel = qeiv2_spd_tmr_as_spd_tm;
80007106:	000100a3          	sb	zero,1(sp)
    mode_config.z_count_inc_mode = qeiv2_z_count_inc_on_phase_count_max;
8000710a:	4785                	li	a5,1
8000710c:	00f10123          	sb	a5,2(sp)
    mode_config.phcnt_max = BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV;
80007110:	6785                	lui	a5,0x1
80007112:	fa078793          	addi	a5,a5,-96 # fa0 <__NOR_CFG_OPTION_segment_size__+0x3a0>
80007116:	c23e                	sw	a5,4(sp)
    mode_config.z_cali_enable = false;
80007118:	00010423          	sb	zero,8(sp)
    mode_config.z_cali_ignore_ab = false;
8000711c:	000104a3          	sb	zero,9(sp)
    mode_config.phcnt_idx = 0;
80007120:	c602                	sw	zero,12(sp)
    qeiv2_config_mode(BLDC_MOTOR_QEI_BASE, &mode_config);
80007122:	878a                	mv	a5,sp
80007124:	85be                	mv	a1,a5
80007126:	f0400537          	lui	a0,0xf0400
8000712a:	d92fe0ef          	jal	800056bc <qeiv2_config_mode>
}
8000712e:	0001                	nop
80007130:	40f2                	lw	ra,28(sp)
80007132:	6105                	addi	sp,sp,32
80007134:	8082                	ret

Disassembly of section .text.get_motor_angle:

80007136 <get_motor_angle>:
{
80007136:	1101                	addi	sp,sp,-32
80007138:	ce06                	sw	ra,28(sp)
    float theta = 0;
8000713a:	c602                	sw	zero,12(sp)
    hpm_mcl_abz_get_theta(BLDC_MOTOR_QEI_BASE, BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV,
8000713c:	0078                	addi	a4,sp,12
8000713e:	8cc1a787          	flw	fa5,-1844(gp) # 80003164 <.LC0>
80007142:	863a                	mv	a2,a4
80007144:	20f78553          	fmv.s	fa0,fa5
80007148:	6785                	lui	a5,0x1
8000714a:	fa078593          	addi	a1,a5,-96 # fa0 <__NOR_CFG_OPTION_segment_size__+0x3a0>
8000714e:	f0400537          	lui	a0,0xf0400
80007152:	efefe0ef          	jal	80005850 <hpm_mcl_abz_get_theta>
    return theta;
80007156:	67b2                	flw	fa5,12(sp)
}
80007158:	20f78553          	fmv.s	fa0,fa5
8000715c:	40f2                	lw	ra,28(sp)
8000715e:	6105                	addi	sp,sp,32
80007160:	8082                	ret

Disassembly of section .text.reset_handler:

80007162 <reset_handler>:
        ;
    }
}

__attribute__((weak)) void reset_handler(void)
{
80007162:	1141                	addi	sp,sp,-16
80007164:	c606                	sw	ra,12(sp)
    fencei();
80007166:	0000100f          	fence.i

    /* Call platform specific hardware initialization */
    system_init();
8000716a:	a46fd0ef          	jal	800043b0 <system_init>

    /* Entry function */
    MAIN_ENTRY();
8000716e:	8e2fd0ef          	jal	80004250 <main>
}
80007172:	0001                	nop
80007174:	40b2                	lw	ra,12(sp)
80007176:	0141                	addi	sp,sp,16
80007178:	8082                	ret

Disassembly of section .text._init:

8000717a <_init>:
__attribute__((weak)) void *__dso_handle = (void *) &__dso_handle;
#endif

__attribute__((weak)) void _init(void)
{
}
8000717a:	0001                	nop
8000717c:	8082                	ret

Disassembly of section .text.mchtmr_isr:

8000717e <mchtmr_isr>:
}
8000717e:	0001                	nop
80007180:	8082                	ret

Disassembly of section .text.swi_isr:

80007182 <swi_isr>:
}
80007182:	0001                	nop
80007184:	8082                	ret

Disassembly of section .text.exception_handler:

80007186 <exception_handler>:

__attribute__((weak)) long exception_handler(long cause, long epc)
{
80007186:	1141                	addi	sp,sp,-16
80007188:	c62a                	sw	a0,12(sp)
8000718a:	c42e                	sw	a1,8(sp)
    switch (cause) {
8000718c:	4732                	lw	a4,12(sp)
8000718e:	47bd                	li	a5,15
80007190:	00e7ea63          	bltu	a5,a4,800071a4 <.L23>
80007194:	47b2                	lw	a5,12(sp)
80007196:	00279713          	slli	a4,a5,0x2
8000719a:	8ec18793          	addi	a5,gp,-1812 # 80003184 <.L7>
8000719e:	97ba                	add	a5,a5,a4
800071a0:	439c                	lw	a5,0(a5)
800071a2:	8782                	jr	a5

800071a4 <.L23>:
    case MCAUSE_LOAD_PAGE_FAULT:
        break;
    case MCAUSE_STORE_AMO_PAGE_FAULT:
        break;
    default:
        break;
800071a4:	0001                	nop
    }
    /* Unhandled Trap */
    return epc;
800071a6:	47a2                	lw	a5,8(sp)
}
800071a8:	853e                	mv	a0,a5
800071aa:	0141                	addi	sp,sp,16
800071ac:	8082                	ret

Disassembly of section .text.enable_plic_feature:

800071ae <enable_plic_feature>:
{
800071ae:	1141                	addi	sp,sp,-16
    uint32_t plic_feature = 0;
800071b0:	c602                	sw	zero,12(sp)
    plic_feature |= HPM_PLIC_FEATURE_VECTORED_MODE;
800071b2:	47b2                	lw	a5,12(sp)
800071b4:	0027e793          	ori	a5,a5,2
800071b8:	c63e                	sw	a5,12(sp)
    plic_feature |= HPM_PLIC_FEATURE_PREEMPTIVE_PRIORITY_IRQ;
800071ba:	47b2                	lw	a5,12(sp)
800071bc:	0017e793          	ori	a5,a5,1
800071c0:	c63e                	sw	a5,12(sp)
800071c2:	e40007b7          	lui	a5,0xe4000
800071c6:	c43e                	sw	a5,8(sp)
800071c8:	47b2                	lw	a5,12(sp)
800071ca:	c23e                	sw	a5,4(sp)

800071cc <.LBB14>:
    *(volatile uint32_t *)(base + HPM_PLIC_FEATURE_OFFSET) = feature;
800071cc:	47a2                	lw	a5,8(sp)
800071ce:	4712                	lw	a4,4(sp)
800071d0:	c398                	sw	a4,0(a5)
}
800071d2:	0001                	nop

800071d4 <.LBE14>:
}
800071d4:	0001                	nop
800071d6:	0141                	addi	sp,sp,16
800071d8:	8082                	ret

Disassembly of section .text.sysctl_clock_target_is_busy:

800071da <sysctl_clock_target_is_busy>:
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] clock target clock
 * @return true if target clock is busy
 */
static inline bool sysctl_clock_target_is_busy(SYSCTL_Type *ptr, uint32_t clock)
{
800071da:	1141                	addi	sp,sp,-16
800071dc:	c62a                	sw	a0,12(sp)
800071de:	c42e                	sw	a1,8(sp)
    return ptr->CLOCK[clock] & SYSCTL_CLOCK_LOC_BUSY_MASK;
800071e0:	4732                	lw	a4,12(sp)
800071e2:	47a2                	lw	a5,8(sp)
800071e4:	60078793          	addi	a5,a5,1536 # e4000600 <__FLASH_segment_end__+0x63000600>
800071e8:	078a                	slli	a5,a5,0x2
800071ea:	97ba                	add	a5,a5,a4
800071ec:	4398                	lw	a4,0(a5)
800071ee:	400007b7          	lui	a5,0x40000
800071f2:	8ff9                	and	a5,a5,a4
800071f4:	00f037b3          	snez	a5,a5
800071f8:	0ff7f793          	zext.b	a5,a5
}
800071fc:	853e                	mv	a0,a5
800071fe:	0141                	addi	sp,sp,16
80007200:	8082                	ret

Disassembly of section .text.sysctl_enable_group_resource:

80007202 <sysctl_enable_group_resource>:
{
80007202:	7179                	addi	sp,sp,-48
80007204:	d606                	sw	ra,44(sp)
80007206:	c62a                	sw	a0,12(sp)
80007208:	87ae                	mv	a5,a1
8000720a:	8736                	mv	a4,a3
8000720c:	00f105a3          	sb	a5,11(sp)
80007210:	87b2                	mv	a5,a2
80007212:	00f11423          	sh	a5,8(sp)
80007216:	87ba                	mv	a5,a4
80007218:	00f10523          	sb	a5,10(sp)
    if (linkable_resource < sysctl_resource_linkable_start) {
8000721c:	00815703          	lhu	a4,8(sp)
80007220:	0ff00793          	li	a5,255
80007224:	00e7e463          	bltu	a5,a4,8000722c <.L59>
        return status_invalid_argument;
80007228:	4789                	li	a5,2
8000722a:	a8e5                	j	80007322 <.L60>

8000722c <.L59>:
    index = (linkable_resource - sysctl_resource_linkable_start) / 32;
8000722c:	00815783          	lhu	a5,8(sp)
80007230:	f0078793          	addi	a5,a5,-256 # 3fffff00 <_extram_size+0x3dffff00>
80007234:	41f7d713          	srai	a4,a5,0x1f
80007238:	8b7d                	andi	a4,a4,31
8000723a:	97ba                	add	a5,a5,a4
8000723c:	8795                	srai	a5,a5,0x5
8000723e:	ce3e                	sw	a5,28(sp)
    offset = (linkable_resource - sysctl_resource_linkable_start) % 32;
80007240:	00815783          	lhu	a5,8(sp)
80007244:	f0078713          	addi	a4,a5,-256
80007248:	41f75793          	srai	a5,a4,0x1f
8000724c:	83ed                	srli	a5,a5,0x1b
8000724e:	973e                	add	a4,a4,a5
80007250:	8b7d                	andi	a4,a4,31
80007252:	40f707b3          	sub	a5,a4,a5
80007256:	cc3e                	sw	a5,24(sp)
    switch (group) {
80007258:	00b14783          	lbu	a5,11(sp)
8000725c:	c789                	beqz	a5,80007266 <.L61>
8000725e:	4705                	li	a4,1
80007260:	04e78f63          	beq	a5,a4,800072be <.L62>
80007264:	a84d                	j	80007316 <.L73>

80007266 <.L61>:
        ptr->GROUP0[index].VALUE = (ptr->GROUP0[index].VALUE & ~(1UL << offset)) | (enable ? (1UL << offset) : 0);
80007266:	4732                	lw	a4,12(sp)
80007268:	47f2                	lw	a5,28(sp)
8000726a:	08078793          	addi	a5,a5,128
8000726e:	0792                	slli	a5,a5,0x4
80007270:	97ba                	add	a5,a5,a4
80007272:	4398                	lw	a4,0(a5)
80007274:	47e2                	lw	a5,24(sp)
80007276:	4685                	li	a3,1
80007278:	00f697b3          	sll	a5,a3,a5
8000727c:	fff7c793          	not	a5,a5
80007280:	8f7d                	and	a4,a4,a5
80007282:	00a14783          	lbu	a5,10(sp)
80007286:	c791                	beqz	a5,80007292 <.L64>
80007288:	47e2                	lw	a5,24(sp)
8000728a:	4685                	li	a3,1
8000728c:	00f697b3          	sll	a5,a3,a5
80007290:	a011                	j	80007294 <.L65>

80007292 <.L64>:
80007292:	4781                	li	a5,0

80007294 <.L65>:
80007294:	8f5d                	or	a4,a4,a5
80007296:	46b2                	lw	a3,12(sp)
80007298:	47f2                	lw	a5,28(sp)
8000729a:	08078793          	addi	a5,a5,128
8000729e:	0792                	slli	a5,a5,0x4
800072a0:	97b6                	add	a5,a5,a3
800072a2:	c398                	sw	a4,0(a5)
        if (enable) {
800072a4:	00a14783          	lbu	a5,10(sp)
800072a8:	cbad                	beqz	a5,8000731a <.L74>
            while (sysctl_resource_target_is_busy(ptr, linkable_resource)) {
800072aa:	0001                	nop

800072ac <.L67>:
800072ac:	00815783          	lhu	a5,8(sp)
800072b0:	85be                	mv	a1,a5
800072b2:	4532                	lw	a0,12(sp)
800072b4:	952fd0ef          	jal	80004406 <sysctl_resource_target_is_busy>
800072b8:	87aa                	mv	a5,a0
800072ba:	fbed                	bnez	a5,800072ac <.L67>
        break;
800072bc:	a8b9                	j	8000731a <.L74>

800072be <.L62>:
        ptr->GROUP1[index].VALUE = (ptr->GROUP1[index].VALUE & ~(1UL << offset)) | (enable ? (1UL << offset) : 0);
800072be:	4732                	lw	a4,12(sp)
800072c0:	47f2                	lw	a5,28(sp)
800072c2:	08478793          	addi	a5,a5,132
800072c6:	0792                	slli	a5,a5,0x4
800072c8:	97ba                	add	a5,a5,a4
800072ca:	4398                	lw	a4,0(a5)
800072cc:	47e2                	lw	a5,24(sp)
800072ce:	4685                	li	a3,1
800072d0:	00f697b3          	sll	a5,a3,a5
800072d4:	fff7c793          	not	a5,a5
800072d8:	8f7d                	and	a4,a4,a5
800072da:	00a14783          	lbu	a5,10(sp)
800072de:	c791                	beqz	a5,800072ea <.L69>
800072e0:	47e2                	lw	a5,24(sp)
800072e2:	4685                	li	a3,1
800072e4:	00f697b3          	sll	a5,a3,a5
800072e8:	a011                	j	800072ec <.L70>

800072ea <.L69>:
800072ea:	4781                	li	a5,0

800072ec <.L70>:
800072ec:	8f5d                	or	a4,a4,a5
800072ee:	46b2                	lw	a3,12(sp)
800072f0:	47f2                	lw	a5,28(sp)
800072f2:	08478793          	addi	a5,a5,132
800072f6:	0792                	slli	a5,a5,0x4
800072f8:	97b6                	add	a5,a5,a3
800072fa:	c398                	sw	a4,0(a5)
        if (enable) {
800072fc:	00a14783          	lbu	a5,10(sp)
80007300:	cf99                	beqz	a5,8000731e <.L75>
            while (sysctl_resource_target_is_busy(ptr, linkable_resource)) {
80007302:	0001                	nop

80007304 <.L72>:
80007304:	00815783          	lhu	a5,8(sp)
80007308:	85be                	mv	a1,a5
8000730a:	4532                	lw	a0,12(sp)
8000730c:	8fafd0ef          	jal	80004406 <sysctl_resource_target_is_busy>
80007310:	87aa                	mv	a5,a0
80007312:	fbed                	bnez	a5,80007304 <.L72>
        break;
80007314:	a029                	j	8000731e <.L75>

80007316 <.L73>:
        return status_invalid_argument;
80007316:	4789                	li	a5,2
80007318:	a029                	j	80007322 <.L60>

8000731a <.L74>:
        break;
8000731a:	0001                	nop
8000731c:	a011                	j	80007320 <.L68>

8000731e <.L75>:
        break;
8000731e:	0001                	nop

80007320 <.L68>:
    return status_success;
80007320:	4781                	li	a5,0

80007322 <.L60>:
}
80007322:	853e                	mv	a0,a5
80007324:	50b2                	lw	ra,44(sp)
80007326:	6145                	addi	sp,sp,48
80007328:	8082                	ret

Disassembly of section .text.clock_get_frequency:

8000732a <clock_get_frequency>:
{
8000732a:	7179                	addi	sp,sp,-48
8000732c:	d606                	sw	ra,44(sp)
8000732e:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
80007330:	ce02                	sw	zero,28(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
80007332:	47b2                	lw	a5,12(sp)
80007334:	83a1                	srli	a5,a5,0x8
80007336:	0ff7f793          	zext.b	a5,a5
8000733a:	cc3e                	sw	a5,24(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
8000733c:	47b2                	lw	a5,12(sp)
8000733e:	0ff7f793          	zext.b	a5,a5
80007342:	ca3e                	sw	a5,20(sp)
    switch (clk_src_type) {
80007344:	4762                	lw	a4,24(sp)
80007346:	47b5                	li	a5,13
80007348:	0ae7e363          	bltu	a5,a4,800073ee <.L16>
8000734c:	47e2                	lw	a5,24(sp)
8000734e:	00279713          	slli	a4,a5,0x2
80007352:	93c18793          	addi	a5,gp,-1732 # 800031d4 <.L18>
80007356:	97ba                	add	a5,a5,a4
80007358:	439c                	lw	a5,0(a5)
8000735a:	8782                	jr	a5

8000735c <.L31>:
        clk_freq = get_frequency_for_ip_in_common_group((clock_node_t) node_or_instance);
8000735c:	47d2                	lw	a5,20(sp)
8000735e:	0ff7f793          	zext.b	a5,a5
80007362:	853e                	mv	a0,a5
80007364:	a88fd0ef          	jal	800045ec <get_frequency_for_ip_in_common_group>
80007368:	ce2a                	sw	a0,28(sp)
        break;
8000736a:	a061                	j	800073f2 <.L32>

8000736c <.L30>:
        clk_freq = get_frequency_for_adc(node_or_instance);
8000736c:	4552                	lw	a0,20(sp)
8000736e:	2079                	jal	800073fc <.LFE150>
80007370:	ce2a                	sw	a0,28(sp)
        break;
80007372:	a041                	j	800073f2 <.L32>

80007374 <.L29>:
        clk_freq = get_frequency_for_i2s(node_or_instance);
80007374:	4552                	lw	a0,20(sp)
80007376:	ae2fd0ef          	jal	80004658 <get_frequency_for_i2s>
8000737a:	ce2a                	sw	a0,28(sp)
        break;
8000737c:	a89d                	j	800073f2 <.L32>

8000737e <.L28>:
        clk_freq = get_frequency_for_ewdg(node_or_instance);
8000737e:	4552                	lw	a0,20(sp)
80007380:	2231                	jal	8000748c <get_frequency_for_ewdg>
80007382:	ce2a                	sw	a0,28(sp)
        break;
80007384:	a0bd                	j	800073f2 <.L32>

80007386 <.L21>:
        clk_freq = get_frequency_for_pewdg();
80007386:	2a2d                	jal	800074c0 <get_frequency_for_pewdg>
80007388:	ce2a                	sw	a0,28(sp)
        break;
8000738a:	a0a5                	j	800073f2 <.L32>

8000738c <.L22>:
        clk_freq = FREQ_PRESET1_OSC0_CLK0;
8000738c:	016e37b7          	lui	a5,0x16e3
80007390:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80007394:	ce3e                	sw	a5,28(sp)
        break;
80007396:	a8b1                	j	800073f2 <.L32>

80007398 <.L27>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_ahb0);
80007398:	4511                	li	a0,4
8000739a:	a52fd0ef          	jal	800045ec <get_frequency_for_ip_in_common_group>
8000739e:	ce2a                	sw	a0,28(sp)
        break;
800073a0:	a889                	j	800073f2 <.L32>

800073a2 <.L26>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axif);
800073a2:	4515                	li	a0,5
800073a4:	a48fd0ef          	jal	800045ec <get_frequency_for_ip_in_common_group>
800073a8:	ce2a                	sw	a0,28(sp)
        break;
800073aa:	a0a1                	j	800073f2 <.L32>

800073ac <.L25>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axis);
800073ac:	4519                	li	a0,6
800073ae:	a3efd0ef          	jal	800045ec <get_frequency_for_ip_in_common_group>
800073b2:	ce2a                	sw	a0,28(sp)
        break;
800073b4:	a83d                	j	800073f2 <.L32>

800073b6 <.L24>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axic);
800073b6:	451d                	li	a0,7
800073b8:	a34fd0ef          	jal	800045ec <get_frequency_for_ip_in_common_group>
800073bc:	ce2a                	sw	a0,28(sp)
        break;
800073be:	a815                	j	800073f2 <.L32>

800073c0 <.L23>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axin);
800073c0:	4521                	li	a0,8
800073c2:	a2afd0ef          	jal	800045ec <get_frequency_for_ip_in_common_group>
800073c6:	ce2a                	sw	a0,28(sp)
        break;
800073c8:	a02d                	j	800073f2 <.L32>

800073ca <.L20>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_cpu0);
800073ca:	4501                	li	a0,0
800073cc:	a20fd0ef          	jal	800045ec <get_frequency_for_ip_in_common_group>
800073d0:	ce2a                	sw	a0,28(sp)
        break;
800073d2:	a005                	j	800073f2 <.L32>

800073d4 <.L19>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_cpu1);
800073d4:	4509                	li	a0,2
800073d6:	a16fd0ef          	jal	800045ec <get_frequency_for_ip_in_common_group>
800073da:	ce2a                	sw	a0,28(sp)
        break;
800073dc:	a819                	j	800073f2 <.L32>

800073de <.L17>:
        clk_freq = get_frequency_for_source((clock_source_t) node_or_instance);
800073de:	47d2                	lw	a5,20(sp)
800073e0:	0ff7f793          	zext.b	a5,a5
800073e4:	853e                	mv	a0,a5
800073e6:	958fd0ef          	jal	8000453e <get_frequency_for_source>
800073ea:	ce2a                	sw	a0,28(sp)
        break;
800073ec:	a019                	j	800073f2 <.L32>

800073ee <.L16>:
        clk_freq = 0UL;
800073ee:	ce02                	sw	zero,28(sp)
        break;
800073f0:	0001                	nop

800073f2 <.L32>:
    return clk_freq;
800073f2:	47f2                	lw	a5,28(sp)
}
800073f4:	853e                	mv	a0,a5
800073f6:	50b2                	lw	ra,44(sp)
800073f8:	6145                	addi	sp,sp,48
800073fa:	8082                	ret

Disassembly of section .text.get_frequency_for_adc:

800073fc <get_frequency_for_adc>:
{
800073fc:	7179                	addi	sp,sp,-48
800073fe:	d606                	sw	ra,44(sp)
80007400:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
80007402:	ce02                	sw	zero,28(sp)
    bool is_mux_valid = false;
80007404:	00010da3          	sb	zero,27(sp)
    clock_node_t node = clock_node_end;
80007408:	04f00793          	li	a5,79
8000740c:	00f10d23          	sb	a5,26(sp)
    if (instance < ADC_INSTANCE_NUM) {
80007410:	4732                	lw	a4,12(sp)
80007412:	478d                	li	a5,3
80007414:	02e7ec63          	bltu	a5,a4,8000744c <.L51>

80007418 <.LBB7>:
        uint32_t mux_in_reg = SYSCTL_ADCCLK_MUX_GET(HPM_SYSCTL->ADCCLK[instance]);
80007418:	f4000737          	lui	a4,0xf4000
8000741c:	47b2                	lw	a5,12(sp)
8000741e:	70078793          	addi	a5,a5,1792
80007422:	078a                	slli	a5,a5,0x2
80007424:	97ba                	add	a5,a5,a4
80007426:	439c                	lw	a5,0(a5)
80007428:	83a1                	srli	a5,a5,0x8
8000742a:	8b85                	andi	a5,a5,1
8000742c:	ca3e                	sw	a5,20(sp)
        if (mux_in_reg < ARRAY_SIZE(s_adc_clk_mux_node)) {
8000742e:	4752                	lw	a4,20(sp)
80007430:	4785                	li	a5,1
80007432:	00e7ed63          	bltu	a5,a4,8000744c <.L51>
            node = s_adc_clk_mux_node[mux_in_reg];
80007436:	c6418713          	addi	a4,gp,-924 # 800034fc <s_adc_clk_mux_node>
8000743a:	47d2                	lw	a5,20(sp)
8000743c:	97ba                	add	a5,a5,a4
8000743e:	0007c783          	lbu	a5,0(a5)
80007442:	00f10d23          	sb	a5,26(sp)
            is_mux_valid = true;
80007446:	4785                	li	a5,1
80007448:	00f10da3          	sb	a5,27(sp)

8000744c <.L51>:
    if (is_mux_valid) {
8000744c:	01b14783          	lbu	a5,27(sp)
80007450:	cb8d                	beqz	a5,80007482 <.L52>
        if (node == clock_node_ahb0) {
80007452:	01a14703          	lbu	a4,26(sp)
80007456:	4791                	li	a5,4
80007458:	00f71763          	bne	a4,a5,80007466 <.L53>
            clk_freq = get_frequency_for_ip_in_common_group(clock_node_ahb0);
8000745c:	4511                	li	a0,4
8000745e:	98efd0ef          	jal	800045ec <get_frequency_for_ip_in_common_group>
80007462:	ce2a                	sw	a0,28(sp)
80007464:	a839                	j	80007482 <.L52>

80007466 <.L53>:
            node += instance;
80007466:	47b2                	lw	a5,12(sp)
80007468:	0ff7f793          	zext.b	a5,a5
8000746c:	01a14703          	lbu	a4,26(sp)
80007470:	97ba                	add	a5,a5,a4
80007472:	00f10d23          	sb	a5,26(sp)
            clk_freq = get_frequency_for_ip_in_common_group(node);
80007476:	01a14783          	lbu	a5,26(sp)
8000747a:	853e                	mv	a0,a5
8000747c:	970fd0ef          	jal	800045ec <get_frequency_for_ip_in_common_group>
80007480:	ce2a                	sw	a0,28(sp)

80007482 <.L52>:
    return clk_freq;
80007482:	47f2                	lw	a5,28(sp)
}
80007484:	853e                	mv	a0,a5
80007486:	50b2                	lw	ra,44(sp)
80007488:	6145                	addi	sp,sp,48
8000748a:	8082                	ret

Disassembly of section .text.get_frequency_for_ewdg:

8000748c <get_frequency_for_ewdg>:
{
8000748c:	7179                	addi	sp,sp,-48
8000748e:	d606                	sw	ra,44(sp)
80007490:	c62a                	sw	a0,12(sp)
    if (EWDG_CTRL0_CLK_SEL_GET(s_wdgs[instance]->CTRL0) == 0) {
80007492:	92c18713          	addi	a4,gp,-1748 # 800031c4 <s_wdgs>
80007496:	47b2                	lw	a5,12(sp)
80007498:	078a                	slli	a5,a5,0x2
8000749a:	97ba                	add	a5,a5,a4
8000749c:	439c                	lw	a5,0(a5)
8000749e:	4398                	lw	a4,0(a5)
800074a0:	200007b7          	lui	a5,0x20000
800074a4:	8ff9                	and	a5,a5,a4
800074a6:	e791                	bnez	a5,800074b2 <.L62>
        freq_in_hz = get_frequency_for_ip_in_common_group(clock_node_ahb0);
800074a8:	4511                	li	a0,4
800074aa:	942fd0ef          	jal	800045ec <get_frequency_for_ip_in_common_group>
800074ae:	ce2a                	sw	a0,28(sp)
800074b0:	a019                	j	800074b6 <.L63>

800074b2 <.L62>:
        freq_in_hz = FREQ_32KHz;
800074b2:	67a1                	lui	a5,0x8
800074b4:	ce3e                	sw	a5,28(sp)

800074b6 <.L63>:
    return freq_in_hz;
800074b6:	47f2                	lw	a5,28(sp)
}
800074b8:	853e                	mv	a0,a5
800074ba:	50b2                	lw	ra,44(sp)
800074bc:	6145                	addi	sp,sp,48
800074be:	8082                	ret

Disassembly of section .text.get_frequency_for_pewdg:

800074c0 <get_frequency_for_pewdg>:
{
800074c0:	1141                	addi	sp,sp,-16
    if (EWDG_CTRL0_CLK_SEL_GET(HPM_PEWDG->CTRL0) == 0) {
800074c2:	f41287b7          	lui	a5,0xf4128
800074c6:	4398                	lw	a4,0(a5)
800074c8:	200007b7          	lui	a5,0x20000
800074cc:	8ff9                	and	a5,a5,a4
800074ce:	e799                	bnez	a5,800074dc <.L66>
        freq_in_hz = FREQ_PRESET1_OSC0_CLK0;
800074d0:	016e37b7          	lui	a5,0x16e3
800074d4:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
800074d8:	c63e                	sw	a5,12(sp)
800074da:	a019                	j	800074e0 <.L67>

800074dc <.L66>:
        freq_in_hz = FREQ_32KHz;
800074dc:	67a1                	lui	a5,0x8
800074de:	c63e                	sw	a5,12(sp)

800074e0 <.L67>:
    return freq_in_hz;
800074e0:	47b2                	lw	a5,12(sp)
}
800074e2:	853e                	mv	a0,a5
800074e4:	0141                	addi	sp,sp,16
800074e6:	8082                	ret

Disassembly of section .text.clock_set_source_divider:

800074e8 <clock_set_source_divider>:
{
800074e8:	7179                	addi	sp,sp,-48
800074ea:	d606                	sw	ra,44(sp)
800074ec:	c62a                	sw	a0,12(sp)
800074ee:	87ae                	mv	a5,a1
800074f0:	c232                	sw	a2,4(sp)
800074f2:	00f105a3          	sb	a5,11(sp)
    hpm_stat_t status = status_success;
800074f6:	ce02                	sw	zero,28(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
800074f8:	47b2                	lw	a5,12(sp)
800074fa:	83a1                	srli	a5,a5,0x8
800074fc:	0ff7f793          	zext.b	a5,a5
80007500:	cc3e                	sw	a5,24(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
80007502:	47b2                	lw	a5,12(sp)
80007504:	0ff7f793          	zext.b	a5,a5
80007508:	ca3e                	sw	a5,20(sp)
    switch (clk_src_type) {
8000750a:	4762                	lw	a4,24(sp)
8000750c:	47b5                	li	a5,13
8000750e:	0ae7e563          	bltu	a5,a4,800075b8 <.L129>
80007512:	47e2                	lw	a5,24(sp)
80007514:	00279713          	slli	a4,a5,0x2
80007518:	99418793          	addi	a5,gp,-1644 # 8000322c <.L131>
8000751c:	97ba                	add	a5,a5,a4
8000751e:	439c                	lw	a5,0(a5)
80007520:	8782                	jr	a5

80007522 <.L140>:
        if ((div < 1U) || (div > 256U)) {
80007522:	4792                	lw	a5,4(sp)
80007524:	c791                	beqz	a5,80007530 <.L141>
80007526:	4712                	lw	a4,4(sp)
80007528:	10000793          	li	a5,256
8000752c:	00e7f763          	bgeu	a5,a4,8000753a <.L142>

80007530 <.L141>:
            status = status_clk_div_invalid;
80007530:	6795                	lui	a5,0x5
80007532:	5f078793          	addi	a5,a5,1520 # 55f0 <__HEAPSIZE__+0x15f0>
80007536:	ce3e                	sw	a5,28(sp)
        break;
80007538:	a069                	j	800075c2 <.L144>

8000753a <.L142>:
            clock_source_t source = GET_CLOCK_SOURCE_FROM_CLK_SRC(src);
8000753a:	00b14783          	lbu	a5,11(sp)
8000753e:	8bbd                	andi	a5,a5,15
80007540:	00f109a3          	sb	a5,19(sp)
            sysctl_config_clock(HPM_SYSCTL, (clock_node_t) node_or_instance, source, div);
80007544:	47d2                	lw	a5,20(sp)
80007546:	0ff7f793          	zext.b	a5,a5
8000754a:	01314703          	lbu	a4,19(sp)
8000754e:	4692                	lw	a3,4(sp)
80007550:	863a                	mv	a2,a4
80007552:	85be                	mv	a1,a5
80007554:	f4000537          	lui	a0,0xf4000
80007558:	ed9fc0ef          	jal	80004430 <sysctl_config_clock>

8000755c <.LBE12>:
        break;
8000755c:	a09d                	j	800075c2 <.L144>

8000755e <.L130>:
        status = status_clk_operation_unsupported;
8000755e:	6795                	lui	a5,0x5
80007560:	5f378793          	addi	a5,a5,1523 # 55f3 <__HEAPSIZE__+0x15f3>
80007564:	ce3e                	sw	a5,28(sp)
        break;
80007566:	a8b1                	j	800075c2 <.L144>

80007568 <.L134>:
        status = status_clk_fixed;
80007568:	6795                	lui	a5,0x5
8000756a:	5fb78793          	addi	a5,a5,1531 # 55fb <__HEAPSIZE__+0x15fb>
8000756e:	ce3e                	sw	a5,28(sp)
        break;
80007570:	a889                	j	800075c2 <.L144>

80007572 <.L139>:
        status = status_clk_shared_ahb;
80007572:	6795                	lui	a5,0x5
80007574:	5f478793          	addi	a5,a5,1524 # 55f4 <__HEAPSIZE__+0x15f4>
80007578:	ce3e                	sw	a5,28(sp)
        break;
8000757a:	a0a1                	j	800075c2 <.L144>

8000757c <.L138>:
        status = status_clk_shared_axif;
8000757c:	6795                	lui	a5,0x5
8000757e:	5f578793          	addi	a5,a5,1525 # 55f5 <__HEAPSIZE__+0x15f5>
80007582:	ce3e                	sw	a5,28(sp)
        break;
80007584:	a83d                	j	800075c2 <.L144>

80007586 <.L137>:
        status = status_clk_shared_axis;
80007586:	6795                	lui	a5,0x5
80007588:	5f678793          	addi	a5,a5,1526 # 55f6 <__HEAPSIZE__+0x15f6>
8000758c:	ce3e                	sw	a5,28(sp)
        break;
8000758e:	a815                	j	800075c2 <.L144>

80007590 <.L136>:
        status = status_clk_shared_axic;
80007590:	6795                	lui	a5,0x5
80007592:	5f778793          	addi	a5,a5,1527 # 55f7 <__HEAPSIZE__+0x15f7>
80007596:	ce3e                	sw	a5,28(sp)
        break;
80007598:	a02d                	j	800075c2 <.L144>

8000759a <.L135>:
        status = status_clk_shared_axin;
8000759a:	6795                	lui	a5,0x5
8000759c:	5f878793          	addi	a5,a5,1528 # 55f8 <__HEAPSIZE__+0x15f8>
800075a0:	ce3e                	sw	a5,28(sp)
        break;
800075a2:	a005                	j	800075c2 <.L144>

800075a4 <.L133>:
        status = status_clk_shared_cpu0;
800075a4:	6795                	lui	a5,0x5
800075a6:	5f978793          	addi	a5,a5,1529 # 55f9 <__HEAPSIZE__+0x15f9>
800075aa:	ce3e                	sw	a5,28(sp)
        break;
800075ac:	a819                	j	800075c2 <.L144>

800075ae <.L132>:
        status = status_clk_shared_cpu1;
800075ae:	6795                	lui	a5,0x5
800075b0:	5fa78793          	addi	a5,a5,1530 # 55fa <__HEAPSIZE__+0x15fa>
800075b4:	ce3e                	sw	a5,28(sp)
        break;
800075b6:	a031                	j	800075c2 <.L144>

800075b8 <.L129>:
        status = status_clk_src_invalid;
800075b8:	6795                	lui	a5,0x5
800075ba:	5f178793          	addi	a5,a5,1521 # 55f1 <__HEAPSIZE__+0x15f1>
800075be:	ce3e                	sw	a5,28(sp)
        break;
800075c0:	0001                	nop

800075c2 <.L144>:
    return status;
800075c2:	47f2                	lw	a5,28(sp)
}
800075c4:	853e                	mv	a0,a5
800075c6:	50b2                	lw	ra,44(sp)
800075c8:	6145                	addi	sp,sp,48
800075ca:	8082                	ret

Disassembly of section .text.clock_connect_group_to_cpu:

800075cc <clock_connect_group_to_cpu>:
{
800075cc:	1141                	addi	sp,sp,-16
800075ce:	c62a                	sw	a0,12(sp)
800075d0:	c42e                	sw	a1,8(sp)
    if (cpu < 2U) {
800075d2:	4722                	lw	a4,8(sp)
800075d4:	4785                	li	a5,1
800075d6:	00e7ee63          	bltu	a5,a4,800075f2 <.L164>
        HPM_SYSCTL->AFFILIATE[cpu].SET = (1UL << group);
800075da:	f40006b7          	lui	a3,0xf4000
800075de:	47b2                	lw	a5,12(sp)
800075e0:	4705                	li	a4,1
800075e2:	00f71733          	sll	a4,a4,a5
800075e6:	47a2                	lw	a5,8(sp)
800075e8:	09078793          	addi	a5,a5,144
800075ec:	0792                	slli	a5,a5,0x4
800075ee:	97b6                	add	a5,a5,a3
800075f0:	c3d8                	sw	a4,4(a5)

800075f2 <.L164>:
}
800075f2:	0001                	nop
800075f4:	0141                	addi	sp,sp,16
800075f6:	8082                	ret

Disassembly of section .text.clock_get_core_clock_ticks_per_ms:

800075f8 <clock_get_core_clock_ticks_per_ms>:
{
800075f8:	1141                	addi	sp,sp,-16
800075fa:	c606                	sw	ra,12(sp)
    if (hpm_core_clock == 0U) {
800075fc:	012007b7          	lui	a5,0x1200
80007600:	0207a783          	lw	a5,32(a5) # 1200020 <hpm_core_clock>
80007604:	e399                	bnez	a5,8000760a <.L172>
        clock_update_core_clock();
80007606:	a10fd0ef          	jal	80004816 <clock_update_core_clock>

8000760a <.L172>:
    return (hpm_core_clock + FREQ_1KHz - 1U) / FREQ_1KHz;
8000760a:	012007b7          	lui	a5,0x1200
8000760e:	0207a783          	lw	a5,32(a5) # 1200020 <hpm_core_clock>
80007612:	3e778713          	addi	a4,a5,999
80007616:	106257b7          	lui	a5,0x10625
8000761a:	dd378793          	addi	a5,a5,-557 # 10624dd3 <_extram_size+0xe624dd3>
8000761e:	02f737b3          	mulhu	a5,a4,a5
80007622:	8399                	srli	a5,a5,0x6
}
80007624:	853e                	mv	a0,a5
80007626:	40b2                	lw	ra,12(sp)
80007628:	0141                	addi	sp,sp,16
8000762a:	8082                	ret

Disassembly of section .text.l1c_dc_invalidate_all:

8000762c <l1c_dc_invalidate_all>:
{
8000762c:	1141                	addi	sp,sp,-16
8000762e:	47dd                	li	a5,23
80007630:	00f107a3          	sb	a5,15(sp)

80007634 <.LBB68>:
}

/* send command */
ATTR_ALWAYS_INLINE static inline void l1c_cctl_cmd(uint8_t cmd)
{
    write_csr(CSR_MCCTLCOMMAND, cmd);
80007634:	00f14783          	lbu	a5,15(sp)
80007638:	7cc79073          	csrw	0x7cc,a5
}
8000763c:	0001                	nop

8000763e <.LBE68>:
}
8000763e:	0001                	nop
80007640:	0141                	addi	sp,sp,16
80007642:	8082                	ret

Disassembly of section .text.init_uart0_pins:

80007644 <init_uart0_pins>:
#include "board.h"


void init_uart0_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PA00].FUNC_CTL = IOC_PA00_FUNC_CTL_UART0_TXD;
80007644:	f40407b7          	lui	a5,0xf4040
80007648:	4709                	li	a4,2
8000764a:	c398                	sw	a4,0(a5)

    HPM_IOC->PAD[IOC_PAD_PA01].FUNC_CTL = IOC_PA01_FUNC_CTL_UART0_RXD;
8000764c:	f40407b7          	lui	a5,0xf4040
80007650:	4709                	li	a4,2
80007652:	c798                	sw	a4,8(a5)
}
80007654:	0001                	nop
80007656:	8082                	ret

Disassembly of section .text.init_uart1_pins:

80007658 <init_uart1_pins>:

void init_uart1_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PY07].FUNC_CTL = IOC_PY07_FUNC_CTL_UART1_TXD;
80007658:	f4040737          	lui	a4,0xf4040
8000765c:	6785                	lui	a5,0x1
8000765e:	97ba                	add	a5,a5,a4
80007660:	4709                	li	a4,2
80007662:	e2e7ac23          	sw	a4,-456(a5) # e38 <__NOR_CFG_OPTION_segment_size__+0x238>
    HPM_PIOC->PAD[IOC_PAD_PY07].FUNC_CTL = PIOC_PY07_FUNC_CTL_SOC_PY_07;
80007666:	f4118737          	lui	a4,0xf4118
8000766a:	6785                	lui	a5,0x1
8000766c:	97ba                	add	a5,a5,a4
8000766e:	470d                	li	a4,3
80007670:	e2e7ac23          	sw	a4,-456(a5) # e38 <__NOR_CFG_OPTION_segment_size__+0x238>

    HPM_IOC->PAD[IOC_PAD_PY06].FUNC_CTL = IOC_PY06_FUNC_CTL_UART1_RXD;
80007674:	f4040737          	lui	a4,0xf4040
80007678:	6785                	lui	a5,0x1
8000767a:	97ba                	add	a5,a5,a4
8000767c:	4709                	li	a4,2
8000767e:	e2e7a823          	sw	a4,-464(a5) # e30 <__NOR_CFG_OPTION_segment_size__+0x230>
    HPM_PIOC->PAD[IOC_PAD_PY06].FUNC_CTL = PIOC_PY06_FUNC_CTL_SOC_PY_06;
80007682:	f4118737          	lui	a4,0xf4118
80007686:	6785                	lui	a5,0x1
80007688:	97ba                	add	a5,a5,a4
8000768a:	470d                	li	a4,3
8000768c:	e2e7a823          	sw	a4,-464(a5) # e30 <__NOR_CFG_OPTION_segment_size__+0x230>
}
80007690:	0001                	nop
80007692:	8082                	ret

Disassembly of section .text.init_uart14_pins:

80007694 <init_uart14_pins>:

void init_uart14_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PF24].FUNC_CTL = IOC_PF24_FUNC_CTL_UART14_TXD;
80007694:	f40407b7          	lui	a5,0xf4040
80007698:	4709                	li	a4,2
8000769a:	5ce7a023          	sw	a4,1472(a5) # f40405c0 <__AHB_SRAM_segment_end__+0x3e385c0>

    HPM_IOC->PAD[IOC_PAD_PF25].FUNC_CTL = IOC_PF25_FUNC_CTL_UART14_RXD;
8000769e:	f40407b7          	lui	a5,0xf4040
800076a2:	4709                	li	a4,2
800076a4:	5ce7a423          	sw	a4,1480(a5) # f40405c8 <__AHB_SRAM_segment_end__+0x3e385c8>
}
800076a8:	0001                	nop
800076aa:	8082                	ret

Disassembly of section .text.init_puart_pins:

800076ac <init_puart_pins>:

void init_puart_pins(void)
{
    HPM_PIOC->PAD[IOC_PAD_PY00].FUNC_CTL = PIOC_PY00_FUNC_CTL_PURT_TXD;
800076ac:	f4118737          	lui	a4,0xf4118
800076b0:	6785                	lui	a5,0x1
800076b2:	97ba                	add	a5,a5,a4
800076b4:	4705                	li	a4,1
800076b6:	e0e7a023          	sw	a4,-512(a5) # e00 <__NOR_CFG_OPTION_segment_size__+0x200>

    HPM_PIOC->PAD[IOC_PAD_PY01].FUNC_CTL = PIOC_PY01_FUNC_CTL_PURT_RXD;
800076ba:	f4118737          	lui	a4,0xf4118
800076be:	6785                	lui	a5,0x1
800076c0:	97ba                	add	a5,a5,a4
800076c2:	4705                	li	a4,1
800076c4:	e0e7a423          	sw	a4,-504(a5) # e08 <__NOR_CFG_OPTION_segment_size__+0x208>
}
800076c8:	0001                	nop
800076ca:	8082                	ret

Disassembly of section .text.init_pwm1_pins:

800076cc <init_pwm1_pins>:
    HPM_IOC->PAD[IOC_PAD_PB05].FUNC_CTL = IOC_PB05_FUNC_CTL_TRGM_P_05;
}

void init_pwm1_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PE08].FUNC_CTL = IOC_PE08_FUNC_CTL_PWM1_P_0;
800076cc:	f40407b7          	lui	a5,0xf4040
800076d0:	4741                	li	a4,16
800076d2:	44e7a023          	sw	a4,1088(a5) # f4040440 <__AHB_SRAM_segment_end__+0x3e38440>

    HPM_IOC->PAD[IOC_PAD_PE09].FUNC_CTL = IOC_PE09_FUNC_CTL_PWM1_P_1;
800076d6:	f40407b7          	lui	a5,0xf4040
800076da:	4741                	li	a4,16
800076dc:	44e7a423          	sw	a4,1096(a5) # f4040448 <__AHB_SRAM_segment_end__+0x3e38448>

    HPM_IOC->PAD[IOC_PAD_PE10].FUNC_CTL = IOC_PE10_FUNC_CTL_PWM1_P_2;
800076e0:	f40407b7          	lui	a5,0xf4040
800076e4:	4741                	li	a4,16
800076e6:	44e7a823          	sw	a4,1104(a5) # f4040450 <__AHB_SRAM_segment_end__+0x3e38450>

    HPM_IOC->PAD[IOC_PAD_PE11].FUNC_CTL = IOC_PE11_FUNC_CTL_PWM1_P_3;
800076ea:	f40407b7          	lui	a5,0xf4040
800076ee:	4741                	li	a4,16
800076f0:	44e7ac23          	sw	a4,1112(a5) # f4040458 <__AHB_SRAM_segment_end__+0x3e38458>

    HPM_IOC->PAD[IOC_PAD_PE12].FUNC_CTL = IOC_PE12_FUNC_CTL_PWM1_P_4;
800076f4:	f40407b7          	lui	a5,0xf4040
800076f8:	4741                	li	a4,16
800076fa:	46e7a023          	sw	a4,1120(a5) # f4040460 <__AHB_SRAM_segment_end__+0x3e38460>

    HPM_IOC->PAD[IOC_PAD_PE13].FUNC_CTL = IOC_PE13_FUNC_CTL_PWM1_P_5;
800076fe:	f40407b7          	lui	a5,0xf4040
80007702:	4741                	li	a4,16
80007704:	46e7a423          	sw	a4,1128(a5) # f4040468 <__AHB_SRAM_segment_end__+0x3e38468>
}
80007708:	0001                	nop
8000770a:	8082                	ret

Disassembly of section .text.init_qeiv2_qei0_ab_pins:

8000770c <init_qeiv2_qei0_ab_pins>:
    HPM_IOC->PAD[IOC_PAD_PB05].FUNC_CTL = IOC_PB05_FUNC_CTL_QEI0_Z;
}

void init_qeiv2_qei0_ab_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PB07].FUNC_CTL = IOC_PB07_FUNC_CTL_QEI0_A;
8000770c:	f40407b7          	lui	a5,0xf4040
80007710:	4751                	li	a4,20
80007712:	12e7ac23          	sw	a4,312(a5) # f4040138 <__AHB_SRAM_segment_end__+0x3e38138>

    HPM_IOC->PAD[IOC_PAD_PB06].FUNC_CTL = IOC_PB06_FUNC_CTL_QEI0_B;
80007716:	f40407b7          	lui	a5,0xf4040
8000771a:	4751                	li	a4,20
8000771c:	12e7a823          	sw	a4,304(a5) # f4040130 <__AHB_SRAM_segment_end__+0x3e38130>
}
80007720:	0001                	nop
80007722:	8082                	ret

Disassembly of section .text.init_adc_bldc_pins:

80007724 <init_adc_bldc_pins>:
}

void init_adc_bldc_pins(void)
{
    /* ADC_IU: ADC0.14 / ADC1.14 */
    HPM_IOC->PAD[IOC_PAD_PF06].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007724:	f40407b7          	lui	a5,0xf4040
80007728:	10000713          	li	a4,256
8000772c:	52e7a823          	sw	a4,1328(a5) # f4040530 <__AHB_SRAM_segment_end__+0x3e38530>

    /* ADC_IV: ADC0.10 / ADC1.10 */
    HPM_IOC->PAD[IOC_PAD_PF08].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007730:	f40407b7          	lui	a5,0xf4040
80007734:	10000713          	li	a4,256
80007738:	54e7a023          	sw	a4,1344(a5) # f4040540 <__AHB_SRAM_segment_end__+0x3e38540>

    /* ADC_IW: ADC2.11 / ADC3.11 */
    HPM_IOC->PAD[IOC_PAD_PF19].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
8000773c:	f40407b7          	lui	a5,0xf4040
80007740:	10000713          	li	a4,256
80007744:	58e7ac23          	sw	a4,1432(a5) # f4040598 <__AHB_SRAM_segment_end__+0x3e38598>

    /* ADC_A: ADC0.1 / ADC1.1 */
    HPM_IOC->PAD[IOC_PAD_PF10].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007748:	f40407b7          	lui	a5,0xf4040
8000774c:	10000713          	li	a4,256
80007750:	54e7a823          	sw	a4,1360(a5) # f4040550 <__AHB_SRAM_segment_end__+0x3e38550>

    /* ADC_B: ADC0.15 / ADC1.15 */
    HPM_IOC->PAD[IOC_PAD_PF07].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007754:	f40407b7          	lui	a5,0xf4040
80007758:	10000713          	li	a4,256
8000775c:	52e7ac23          	sw	a4,1336(a5) # f4040538 <__AHB_SRAM_segment_end__+0x3e38538>

    /* ADC_C: ADC2.00 / ADC3.00 */
    HPM_IOC->PAD[IOC_PAD_PF27].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007760:	f40407b7          	lui	a5,0xf4040
80007764:	10000713          	li	a4,256
80007768:	5ce7ac23          	sw	a4,1496(a5) # f40405d8 <__AHB_SRAM_segment_end__+0x3e385d8>

    /* ADC_D: ADC2.03 / ADC3.03 */
    HPM_IOC->PAD[IOC_PAD_PF20].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
8000776c:	f40407b7          	lui	a5,0xf4040
80007770:	10000713          	li	a4,256
80007774:	5ae7a023          	sw	a4,1440(a5) # f40405a0 <__AHB_SRAM_segment_end__+0x3e385a0>
}
80007778:	0001                	nop
8000777a:	8082                	ret

Disassembly of section .text.gptmr_check_status:

8000777c <gptmr_check_status>:
 *
 * @param [in] ptr GPTMR base address
 * @param [in] mask channel flag mask
 */
static inline bool gptmr_check_status(GPTMR_Type *ptr, uint32_t mask)
{
8000777c:	1141                	addi	sp,sp,-16
8000777e:	c62a                	sw	a0,12(sp)
80007780:	c42e                	sw	a1,8(sp)
    return (ptr->SR & mask) == mask;
80007782:	47b2                	lw	a5,12(sp)
80007784:	2007a703          	lw	a4,512(a5)
80007788:	47a2                	lw	a5,8(sp)
8000778a:	8ff9                	and	a5,a5,a4
8000778c:	4722                	lw	a4,8(sp)
8000778e:	40f707b3          	sub	a5,a4,a5
80007792:	0017b793          	seqz	a5,a5
80007796:	0ff7f793          	zext.b	a5,a5
}
8000779a:	853e                	mv	a0,a5
8000779c:	0141                	addi	sp,sp,16
8000779e:	8082                	ret

Disassembly of section .text.gptmr_clear_status:

800077a0 <gptmr_clear_status>:
 *
 * @param [in] ptr GPTMR base address
 * @param [in] mask channel flag mask
 */
static inline void gptmr_clear_status(GPTMR_Type *ptr, uint32_t mask)
{
800077a0:	1141                	addi	sp,sp,-16
800077a2:	c62a                	sw	a0,12(sp)
800077a4:	c42e                	sw	a1,8(sp)
    ptr->SR = mask;
800077a6:	47b2                	lw	a5,12(sp)
800077a8:	4722                	lw	a4,8(sp)
800077aa:	20e7a023          	sw	a4,512(a5)
}
800077ae:	0001                	nop
800077b0:	0141                	addi	sp,sp,16
800077b2:	8082                	ret

Disassembly of section .text.board_init_console:

800077b4 <board_init_console>:
{
800077b4:	1101                	addi	sp,sp,-32
800077b6:	ce06                	sw	ra,28(sp)
    init_uart_pins((UART_Type *) BOARD_CONSOLE_UART_BASE);
800077b8:	f0040537          	lui	a0,0xf0040
800077bc:	2ee5                	jal	80007bb4 <init_uart_pins>
    clock_add_to_group(BOARD_CONSOLE_UART_CLK_NAME, 0);
800077be:	4581                	li	a1,0
800077c0:	012107b7          	lui	a5,0x1210
800077c4:	02178513          	addi	a0,a5,33 # 1210021 <__AXI_SRAM_segment_used_end__+0xffb9>
800077c8:	f83fc0ef          	jal	8000474a <clock_add_to_group>
    cfg.type = BOARD_CONSOLE_TYPE;
800077cc:	c002                	sw	zero,0(sp)
    cfg.base = (uint32_t) BOARD_CONSOLE_UART_BASE;
800077ce:	f00407b7          	lui	a5,0xf0040
800077d2:	c23e                	sw	a5,4(sp)
    cfg.src_freq_in_hz = clock_get_frequency(BOARD_CONSOLE_UART_CLK_NAME);
800077d4:	012107b7          	lui	a5,0x1210
800077d8:	02178513          	addi	a0,a5,33 # 1210021 <__AXI_SRAM_segment_used_end__+0xffb9>
800077dc:	36b9                	jal	8000732a <clock_get_frequency>
800077de:	87aa                	mv	a5,a0
800077e0:	c43e                	sw	a5,8(sp)
    cfg.baudrate = BOARD_CONSOLE_UART_BAUDRATE;
800077e2:	67f1                	lui	a5,0x1c
800077e4:	20078793          	addi	a5,a5,512 # 1c200 <__AHB_SRAM_segment_size__+0x14200>
800077e8:	c63e                	sw	a5,12(sp)
    if (status_success != console_init(&cfg)) {
800077ea:	878a                	mv	a5,sp
800077ec:	853e                	mv	a0,a5
800077ee:	720010ef          	jal	80008f0e <console_init>
800077f2:	87aa                	mv	a5,a0
800077f4:	c391                	beqz	a5,800077f8 <.L48>

800077f6 <.L47>:
        while (1) {
800077f6:	a001                	j	800077f6 <.L47>

800077f8 <.L48>:
}
800077f8:	0001                	nop
800077fa:	40f2                	lw	ra,28(sp)
800077fc:	6105                	addi	sp,sp,32
800077fe:	8082                	ret

Disassembly of section .text.board_print_clock_freq:

80007800 <board_print_clock_freq>:
{
80007800:	1141                	addi	sp,sp,-16
80007802:	c606                	sw	ra,12(sp)
    printf("==============================\n");
80007804:	c7818513          	addi	a0,gp,-904 # 80003510 <.LC0>
80007808:	fa4fe0ef          	jal	80005fac <printf>
    printf(" %s clock summary\n", BOARD_NAME);
8000780c:	c9818593          	addi	a1,gp,-872 # 80003530 <.LC1>
80007810:	ca418513          	addi	a0,gp,-860 # 8000353c <.LC2>
80007814:	f98fe0ef          	jal	80005fac <printf>
    printf("==============================\n");
80007818:	c7818513          	addi	a0,gp,-904 # 80003510 <.LC0>
8000781c:	f90fe0ef          	jal	80005fac <printf>
    printf("cpu0:\t\t %dHz\n", clock_get_frequency(clock_cpu0));
80007820:	4501                	li	a0,0
80007822:	3621                	jal	8000732a <clock_get_frequency>
80007824:	87aa                	mv	a5,a0
80007826:	85be                	mv	a1,a5
80007828:	cb818513          	addi	a0,gp,-840 # 80003550 <.LC3>
8000782c:	f80fe0ef          	jal	80005fac <printf>
    printf("cpu1:\t\t %dHz\n", clock_get_frequency(clock_cpu1));
80007830:	000807b7          	lui	a5,0x80
80007834:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80007838:	3ccd                	jal	8000732a <clock_get_frequency>
8000783a:	87aa                	mv	a5,a0
8000783c:	85be                	mv	a1,a5
8000783e:	cc818513          	addi	a0,gp,-824 # 80003560 <.LC4>
80007842:	f6afe0ef          	jal	80005fac <printf>
    printf("ahb:\t\t %luHz\n", clock_get_frequency(clock_ahb0));
80007846:	010007b7          	lui	a5,0x1000
8000784a:	00478513          	addi	a0,a5,4 # 1000004 <_flash_size+0x4>
8000784e:	3cf1                	jal	8000732a <clock_get_frequency>
80007850:	87aa                	mv	a5,a0
80007852:	85be                	mv	a1,a5
80007854:	cd818513          	addi	a0,gp,-808 # 80003570 <.LC5>
80007858:	f54fe0ef          	jal	80005fac <printf>
    printf("axif:\t\t %dHz\n", clock_get_frequency(clock_axif));
8000785c:	77c1                	lui	a5,0xffff0
8000785e:	00578513          	addi	a0,a5,5 # ffff0005 <__AHB_SRAM_segment_end__+0xfde8005>
80007862:	34e1                	jal	8000732a <clock_get_frequency>
80007864:	87aa                	mv	a5,a0
80007866:	85be                	mv	a1,a5
80007868:	ce818513          	addi	a0,gp,-792 # 80003580 <.LC6>
8000786c:	f40fe0ef          	jal	80005fac <printf>
    printf("axis:\t\t %dHz\n", clock_get_frequency(clock_axis));
80007870:	010107b7          	lui	a5,0x1010
80007874:	00678513          	addi	a0,a5,6 # 1010006 <_flash_size+0x10006>
80007878:	3c4d                	jal	8000732a <clock_get_frequency>
8000787a:	87aa                	mv	a5,a0
8000787c:	85be                	mv	a1,a5
8000787e:	cf818513          	addi	a0,gp,-776 # 80003590 <.LC7>
80007882:	f2afe0ef          	jal	80005fac <printf>
    printf("axic:\t\t %dHz\n", clock_get_frequency(clock_axic));
80007886:	010207b7          	lui	a5,0x1020
8000788a:	00778513          	addi	a0,a5,7 # 1020007 <_flash_size+0x20007>
8000788e:	3c71                	jal	8000732a <clock_get_frequency>
80007890:	87aa                	mv	a5,a0
80007892:	85be                	mv	a1,a5
80007894:	d0818513          	addi	a0,gp,-760 # 800035a0 <.LC8>
80007898:	f14fe0ef          	jal	80005fac <printf>
    printf("axin:\t\t %dHz\n", clock_get_frequency(clock_axin));
8000789c:	010307b7          	lui	a5,0x1030
800078a0:	00878513          	addi	a0,a5,8 # 1030008 <_flash_size+0x30008>
800078a4:	3459                	jal	8000732a <clock_get_frequency>
800078a6:	87aa                	mv	a5,a0
800078a8:	85be                	mv	a1,a5
800078aa:	d1818513          	addi	a0,gp,-744 # 800035b0 <.LC9>
800078ae:	efefe0ef          	jal	80005fac <printf>
    printf("xpi0:\t\t %dHz\n", clock_get_frequency(clock_xpi0));
800078b2:	016f07b7          	lui	a5,0x16f0
800078b6:	03f78513          	addi	a0,a5,63 # 16f003f <__SHARE_RAM_segment_end__+0x3f003f>
800078ba:	3c85                	jal	8000732a <clock_get_frequency>
800078bc:	87aa                	mv	a5,a0
800078be:	85be                	mv	a1,a5
800078c0:	d2818513          	addi	a0,gp,-728 # 800035c0 <.LC10>
800078c4:	ee8fe0ef          	jal	80005fac <printf>
    printf("femc:\t\t %luHz\n", clock_get_frequency(clock_femc));
800078c8:	017007b7          	lui	a5,0x1700
800078cc:	04078513          	addi	a0,a5,64 # 1700040 <__SHARE_RAM_segment_end__+0x400040>
800078d0:	3ca9                	jal	8000732a <clock_get_frequency>
800078d2:	87aa                	mv	a5,a0
800078d4:	85be                	mv	a1,a5
800078d6:	d3818513          	addi	a0,gp,-712 # 800035d0 <.LC11>
800078da:	ed2fe0ef          	jal	80005fac <printf>
    printf("mchtmr0:\t %dHz\n", clock_get_frequency(clock_mchtmr0));
800078de:	010607b7          	lui	a5,0x1060
800078e2:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
800078e6:	3491                	jal	8000732a <clock_get_frequency>
800078e8:	87aa                	mv	a5,a0
800078ea:	85be                	mv	a1,a5
800078ec:	d4818513          	addi	a0,gp,-696 # 800035e0 <.LC12>
800078f0:	ebcfe0ef          	jal	80005fac <printf>
    printf("mchtmr1:\t %dHz\n", clock_get_frequency(clock_mchtmr1));
800078f4:	010807b7          	lui	a5,0x1080
800078f8:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
800078fc:	343d                	jal	8000732a <clock_get_frequency>
800078fe:	87aa                	mv	a5,a0
80007900:	85be                	mv	a1,a5
80007902:	d5818513          	addi	a0,gp,-680 # 800035f0 <.LC13>
80007906:	ea6fe0ef          	jal	80005fac <printf>
    printf("==============================\n");
8000790a:	c7818513          	addi	a0,gp,-904 # 80003510 <.LC0>
8000790e:	e9efe0ef          	jal	80005fac <printf>
}
80007912:	0001                	nop
80007914:	40b2                	lw	ra,12(sp)
80007916:	0141                	addi	sp,sp,16
80007918:	8082                	ret

Disassembly of section .text.board_turnoff_rgb_led:

8000791a <board_turnoff_rgb_led>:
{
8000791a:	1141                	addi	sp,sp,-16
    uint32_t pad_ctl = IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_PS_SET(BOARD_LED_OFF_LEVEL);
8000791c:	000207b7          	lui	a5,0x20
80007920:	c63e                	sw	a5,12(sp)
    HPM_IOC->PAD[IOC_PAD_PE14].FUNC_CTL = IOC_PE14_FUNC_CTL_GPIO_E_14;
80007922:	f40407b7          	lui	a5,0xf4040
80007926:	4607a823          	sw	zero,1136(a5) # f4040470 <__AHB_SRAM_segment_end__+0x3e38470>
    HPM_IOC->PAD[IOC_PAD_PE15].FUNC_CTL = IOC_PE15_FUNC_CTL_GPIO_E_15;
8000792a:	f40407b7          	lui	a5,0xf4040
8000792e:	4607ac23          	sw	zero,1144(a5) # f4040478 <__AHB_SRAM_segment_end__+0x3e38478>
    HPM_IOC->PAD[IOC_PAD_PE04].FUNC_CTL = IOC_PE04_FUNC_CTL_GPIO_E_04;
80007932:	f40407b7          	lui	a5,0xf4040
80007936:	4207a023          	sw	zero,1056(a5) # f4040420 <__AHB_SRAM_segment_end__+0x3e38420>
    HPM_IOC->PAD[IOC_PAD_PE14].PAD_CTL = pad_ctl;
8000793a:	f40407b7          	lui	a5,0xf4040
8000793e:	4732                	lw	a4,12(sp)
80007940:	46e7aa23          	sw	a4,1140(a5) # f4040474 <__AHB_SRAM_segment_end__+0x3e38474>
    HPM_IOC->PAD[IOC_PAD_PE15].PAD_CTL = pad_ctl;
80007944:	f40407b7          	lui	a5,0xf4040
80007948:	4732                	lw	a4,12(sp)
8000794a:	46e7ae23          	sw	a4,1148(a5) # f404047c <__AHB_SRAM_segment_end__+0x3e3847c>
    HPM_IOC->PAD[IOC_PAD_PE04].PAD_CTL = pad_ctl;
8000794e:	f40407b7          	lui	a5,0xf4040
80007952:	4732                	lw	a4,12(sp)
80007954:	42e7a223          	sw	a4,1060(a5) # f4040424 <__AHB_SRAM_segment_end__+0x3e38424>
}
80007958:	0001                	nop
8000795a:	0141                	addi	sp,sp,16
8000795c:	8082                	ret

Disassembly of section .text.board_init:

8000795e <board_init>:
{
8000795e:	1141                	addi	sp,sp,-16
80007960:	c606                	sw	ra,12(sp)
    board_turnoff_rgb_led();
80007962:	3f65                	jal	8000791a <board_turnoff_rgb_led>
    board_init_clock();
80007964:	fdffc0ef          	jal	80004942 <board_init_clock>
    board_init_console();
80007968:	35b1                	jal	800077b4 <board_init_console>
    board_init_pmp();
8000796a:	2015                	jal	8000798e <board_init_pmp>
    board_print_clock_freq();
8000796c:	3d51                	jal	80007800 <board_print_clock_freq>
    board_print_banner();
8000796e:	f9ffc0ef          	jal	8000490c <board_print_banner>
}
80007972:	0001                	nop
80007974:	40b2                	lw	ra,12(sp)
80007976:	0141                	addi	sp,sp,16
80007978:	8082                	ret

Disassembly of section .text.board_delay_ms:

8000797a <board_delay_ms>:
{
8000797a:	1101                	addi	sp,sp,-32
8000797c:	ce06                	sw	ra,28(sp)
8000797e:	c62a                	sw	a0,12(sp)
    clock_cpu_delay_ms(ms);
80007980:	4532                	lw	a0,12(sp)
80007982:	e03fc0ef          	jal	80004784 <clock_cpu_delay_ms>
}
80007986:	0001                	nop
80007988:	40f2                	lw	ra,28(sp)
8000798a:	6105                	addi	sp,sp,32
8000798c:	8082                	ret

Disassembly of section .text.board_init_pmp:

8000798e <board_init_pmp>:
{
8000798e:	712d                	addi	sp,sp,-288
80007990:	10112e23          	sw	ra,284(sp)
    pmp_entry_t pmp_entry[16] = {0};
80007994:	878a                	mv	a5,sp
80007996:	10000713          	li	a4,256
8000799a:	863a                	mv	a2,a4
8000799c:	4581                	li	a1,0
8000799e:	853e                	mv	a0,a5
800079a0:	2ba020ef          	jal	80009c5a <memset>
    uint8_t index = 0;
800079a4:	100107a3          	sb	zero,271(sp)
    pmp_entry[index].pmp_addr = 0xFFFFFFFF;
800079a8:	10f14783          	lbu	a5,271(sp)
800079ac:	0792                	slli	a5,a5,0x4
800079ae:	11078793          	addi	a5,a5,272
800079b2:	978a                	add	a5,a5,sp
800079b4:	577d                	li	a4,-1
800079b6:	eee7aa23          	sw	a4,-268(a5)
    pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
800079ba:	10f14783          	lbu	a5,271(sp)
800079be:	0792                	slli	a5,a5,0x4
800079c0:	11078793          	addi	a5,a5,272
800079c4:	978a                	add	a5,a5,sp
800079c6:	477d                	li	a4,31
800079c8:	eee78823          	sb	a4,-272(a5)
    index++;
800079cc:	10f14783          	lbu	a5,271(sp)
800079d0:	0785                	addi	a5,a5,1
800079d2:	10f107a3          	sb	a5,271(sp)
    start_addr = (uint32_t) __noncacheable_start__;
800079d6:	012807b7          	lui	a5,0x1280
800079da:	00078793          	mv	a5,a5
800079de:	10f12423          	sw	a5,264(sp)
    end_addr = (uint32_t) __noncacheable_end__;
800079e2:	012c07b7          	lui	a5,0x12c0
800079e6:	00078793          	mv	a5,a5
800079ea:	10f12223          	sw	a5,260(sp)
    length = end_addr - start_addr;
800079ee:	10412703          	lw	a4,260(sp)
800079f2:	10812783          	lw	a5,264(sp)
800079f6:	40f707b3          	sub	a5,a4,a5
800079fa:	10f12023          	sw	a5,256(sp)
    if (length > 0) {
800079fe:	10012783          	lw	a5,256(sp)
80007a02:	cfc5                	beqz	a5,80007aba <.L127>
        assert((length & (length - 1U)) == 0U);
80007a04:	10012783          	lw	a5,256(sp)
80007a08:	fff78713          	addi	a4,a5,-1 # 12bffff <__AXI_SRAM_segment_end__+0x3ffff>
80007a0c:	10012783          	lw	a5,256(sp)
80007a10:	8ff9                	and	a5,a5,a4
80007a12:	cb89                	beqz	a5,80007a24 <.L128>
80007a14:	20500613          	li	a2,517
80007a18:	07818593          	addi	a1,gp,120 # 80003910 <.LC21>
80007a1c:	0b418513          	addi	a0,gp,180 # 8000394c <.LC22>
80007a20:	eeffd0ef          	jal	8000590e <__SEGGER_RTL_X_assert>

80007a24 <.L128>:
        assert((start_addr & (length - 1U)) == 0U);
80007a24:	10012783          	lw	a5,256(sp)
80007a28:	fff78713          	addi	a4,a5,-1
80007a2c:	10812783          	lw	a5,264(sp)
80007a30:	8ff9                	and	a5,a5,a4
80007a32:	cb89                	beqz	a5,80007a44 <.L129>
80007a34:	20600613          	li	a2,518
80007a38:	07818593          	addi	a1,gp,120 # 80003910 <.LC21>
80007a3c:	0d418513          	addi	a0,gp,212 # 8000396c <.LC23>
80007a40:	ecffd0ef          	jal	8000590e <__SEGGER_RTL_X_assert>

80007a44 <.L129>:
        pmp_entry[index].pmp_addr = PMP_NAPOT_ADDR(start_addr, length);
80007a44:	10012783          	lw	a5,256(sp)
80007a48:	0017d713          	srli	a4,a5,0x1
80007a4c:	10812783          	lw	a5,264(sp)
80007a50:	97ba                	add	a5,a5,a4
80007a52:	fff78713          	addi	a4,a5,-1
80007a56:	10f14783          	lbu	a5,271(sp)
80007a5a:	8309                	srli	a4,a4,0x2
80007a5c:	0792                	slli	a5,a5,0x4
80007a5e:	11078793          	addi	a5,a5,272
80007a62:	978a                	add	a5,a5,sp
80007a64:	eee7aa23          	sw	a4,-268(a5)
        pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
80007a68:	10f14783          	lbu	a5,271(sp)
80007a6c:	0792                	slli	a5,a5,0x4
80007a6e:	11078793          	addi	a5,a5,272
80007a72:	978a                	add	a5,a5,sp
80007a74:	477d                	li	a4,31
80007a76:	eee78823          	sb	a4,-272(a5)
        pmp_entry[index].pma_addr = PMA_NAPOT_ADDR(start_addr, length);
80007a7a:	10012783          	lw	a5,256(sp)
80007a7e:	0017d713          	srli	a4,a5,0x1
80007a82:	10812783          	lw	a5,264(sp)
80007a86:	97ba                	add	a5,a5,a4
80007a88:	fff78713          	addi	a4,a5,-1
80007a8c:	10f14783          	lbu	a5,271(sp)
80007a90:	8309                	srli	a4,a4,0x2
80007a92:	0792                	slli	a5,a5,0x4
80007a94:	11078793          	addi	a5,a5,272
80007a98:	978a                	add	a5,a5,sp
80007a9a:	eee7ae23          	sw	a4,-260(a5)
        pmp_entry[index].pma_cfg.val = PMA_CFG(ADDR_MATCH_NAPOT, MEM_TYPE_MEM_NON_CACHE_BUF, AMO_EN);
80007a9e:	10f14783          	lbu	a5,271(sp)
80007aa2:	0792                	slli	a5,a5,0x4
80007aa4:	11078793          	addi	a5,a5,272
80007aa8:	978a                	add	a5,a5,sp
80007aaa:	473d                	li	a4,15
80007aac:	eee78c23          	sb	a4,-264(a5)
        index++;
80007ab0:	10f14783          	lbu	a5,271(sp)
80007ab4:	0785                	addi	a5,a5,1
80007ab6:	10f107a3          	sb	a5,271(sp)

80007aba <.L127>:
    start_addr = (uint32_t)__share_mem_start__;
80007aba:	012fc7b7          	lui	a5,0x12fc
80007abe:	00078793          	mv	a5,a5
80007ac2:	10f12423          	sw	a5,264(sp)
    end_addr = (uint32_t)__share_mem_end__;
80007ac6:	013007b7          	lui	a5,0x1300
80007aca:	00078793          	mv	a5,a5
80007ace:	10f12223          	sw	a5,260(sp)
    length = end_addr - start_addr;
80007ad2:	10412703          	lw	a4,260(sp)
80007ad6:	10812783          	lw	a5,264(sp)
80007ada:	40f707b3          	sub	a5,a4,a5
80007ade:	10f12023          	sw	a5,256(sp)
    if (length > 0) {
80007ae2:	10012783          	lw	a5,256(sp)
80007ae6:	cfc5                	beqz	a5,80007b9e <.L130>
        assert((length & (length - 1U)) == 0U);
80007ae8:	10012783          	lw	a5,256(sp)
80007aec:	fff78713          	addi	a4,a5,-1 # 12fffff <__SHARE_RAM_segment_start__+0x3fff>
80007af0:	10012783          	lw	a5,256(sp)
80007af4:	8ff9                	and	a5,a5,a4
80007af6:	cb89                	beqz	a5,80007b08 <.L131>
80007af8:	21600613          	li	a2,534
80007afc:	07818593          	addi	a1,gp,120 # 80003910 <.LC21>
80007b00:	0b418513          	addi	a0,gp,180 # 8000394c <.LC22>
80007b04:	e0bfd0ef          	jal	8000590e <__SEGGER_RTL_X_assert>

80007b08 <.L131>:
        assert((start_addr & (length - 1U)) == 0U);
80007b08:	10012783          	lw	a5,256(sp)
80007b0c:	fff78713          	addi	a4,a5,-1
80007b10:	10812783          	lw	a5,264(sp)
80007b14:	8ff9                	and	a5,a5,a4
80007b16:	cb89                	beqz	a5,80007b28 <.L132>
80007b18:	21700613          	li	a2,535
80007b1c:	07818593          	addi	a1,gp,120 # 80003910 <.LC21>
80007b20:	0d418513          	addi	a0,gp,212 # 8000396c <.LC23>
80007b24:	debfd0ef          	jal	8000590e <__SEGGER_RTL_X_assert>

80007b28 <.L132>:
        pmp_entry[index].pmp_addr = PMP_NAPOT_ADDR(start_addr, length);
80007b28:	10012783          	lw	a5,256(sp)
80007b2c:	0017d713          	srli	a4,a5,0x1
80007b30:	10812783          	lw	a5,264(sp)
80007b34:	97ba                	add	a5,a5,a4
80007b36:	fff78713          	addi	a4,a5,-1
80007b3a:	10f14783          	lbu	a5,271(sp)
80007b3e:	8309                	srli	a4,a4,0x2
80007b40:	0792                	slli	a5,a5,0x4
80007b42:	11078793          	addi	a5,a5,272
80007b46:	978a                	add	a5,a5,sp
80007b48:	eee7aa23          	sw	a4,-268(a5)
        pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
80007b4c:	10f14783          	lbu	a5,271(sp)
80007b50:	0792                	slli	a5,a5,0x4
80007b52:	11078793          	addi	a5,a5,272
80007b56:	978a                	add	a5,a5,sp
80007b58:	477d                	li	a4,31
80007b5a:	eee78823          	sb	a4,-272(a5)
        pmp_entry[index].pma_addr = PMA_NAPOT_ADDR(start_addr, length);
80007b5e:	10012783          	lw	a5,256(sp)
80007b62:	0017d713          	srli	a4,a5,0x1
80007b66:	10812783          	lw	a5,264(sp)
80007b6a:	97ba                	add	a5,a5,a4
80007b6c:	fff78713          	addi	a4,a5,-1
80007b70:	10f14783          	lbu	a5,271(sp)
80007b74:	8309                	srli	a4,a4,0x2
80007b76:	0792                	slli	a5,a5,0x4
80007b78:	11078793          	addi	a5,a5,272
80007b7c:	978a                	add	a5,a5,sp
80007b7e:	eee7ae23          	sw	a4,-260(a5)
        pmp_entry[index].pma_cfg.val = PMA_CFG(ADDR_MATCH_NAPOT, MEM_TYPE_MEM_NON_CACHE_BUF, AMO_EN);
80007b82:	10f14783          	lbu	a5,271(sp)
80007b86:	0792                	slli	a5,a5,0x4
80007b88:	11078793          	addi	a5,a5,272
80007b8c:	978a                	add	a5,a5,sp
80007b8e:	473d                	li	a4,15
80007b90:	eee78c23          	sb	a4,-264(a5)
        index++;
80007b94:	10f14783          	lbu	a5,271(sp)
80007b98:	0785                	addi	a5,a5,1
80007b9a:	10f107a3          	sb	a5,271(sp)

80007b9e <.L130>:
    pmp_config(&pmp_entry[0], index);
80007b9e:	10f14703          	lbu	a4,271(sp)
80007ba2:	878a                	mv	a5,sp
80007ba4:	85ba                	mv	a1,a4
80007ba6:	853e                	mv	a0,a5
80007ba8:	2b89                	jal	800080fa <pmp_config>
}
80007baa:	0001                	nop
80007bac:	11c12083          	lw	ra,284(sp)
80007bb0:	6115                	addi	sp,sp,288
80007bb2:	8082                	ret

Disassembly of section .text.init_uart_pins:

80007bb4 <init_uart_pins>:
    }
}
#endif

void init_uart_pins(UART_Type *ptr)
{
80007bb4:	1101                	addi	sp,sp,-32
80007bb6:	ce06                	sw	ra,28(sp)
80007bb8:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_UART0) {
80007bba:	4732                	lw	a4,12(sp)
80007bbc:	f00407b7          	lui	a5,0xf0040
80007bc0:	00f71463          	bne	a4,a5,80007bc8 <.L252>
        init_uart0_pins();
80007bc4:	3441                	jal	80007644 <init_uart0_pins>
    } else if (ptr == HPM_PUART) {
        init_puart_pins();
    } else {
        ;
    }
}
80007bc6:	a02d                	j	80007bf0 <.L256>

80007bc8 <.L252>:
    } else if (ptr == HPM_UART1) {
80007bc8:	4732                	lw	a4,12(sp)
80007bca:	f00447b7          	lui	a5,0xf0044
80007bce:	00f71463          	bne	a4,a5,80007bd6 <.L254>
        init_uart1_pins();
80007bd2:	3459                	jal	80007658 <init_uart1_pins>
}
80007bd4:	a831                	j	80007bf0 <.L256>

80007bd6 <.L254>:
    } else if (ptr == HPM_UART14) {
80007bd6:	4732                	lw	a4,12(sp)
80007bd8:	f01987b7          	lui	a5,0xf0198
80007bdc:	00f71463          	bne	a4,a5,80007be4 <.L255>
        init_uart14_pins();
80007be0:	3c55                	jal	80007694 <init_uart14_pins>
}
80007be2:	a039                	j	80007bf0 <.L256>

80007be4 <.L255>:
    } else if (ptr == HPM_PUART) {
80007be4:	4732                	lw	a4,12(sp)
80007be6:	f41247b7          	lui	a5,0xf4124
80007bea:	00f71363          	bne	a4,a5,80007bf0 <.L256>
        init_puart_pins();
80007bee:	3c7d                	jal	800076ac <init_puart_pins>

80007bf0 <.L256>:
}
80007bf0:	0001                	nop
80007bf2:	40f2                	lw	ra,28(sp)
80007bf4:	6105                	addi	sp,sp,32
80007bf6:	8082                	ret

Disassembly of section .text.init_qei_trgm_pins:

80007bf8 <init_qei_trgm_pins>:
{
    init_qeiv2_uvw_pins(BOARD_BLDC_QEIV2_BASE);
}

void init_qei_trgm_pins(void)
{
80007bf8:	1141                	addi	sp,sp,-16
80007bfa:	c606                	sw	ra,12(sp)
    init_qeiv2_ab_pins(BOARD_BLDC_QEIV2_BASE);
80007bfc:	f0400537          	lui	a0,0xf0400
80007c00:	2015                	jal	80007c24 <init_qeiv2_ab_pins>
}
80007c02:	0001                	nop
80007c04:	40b2                	lw	ra,12(sp)
80007c06:	0141                	addi	sp,sp,16
80007c08:	8082                	ret

Disassembly of section .text.init_pwm_pins:

80007c0a <init_pwm_pins>:

void init_pwm_pins(PWMV2_Type *ptr)
{
80007c0a:	1101                	addi	sp,sp,-32
80007c0c:	ce06                	sw	ra,28(sp)
80007c0e:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_PWM1) {
80007c10:	4732                	lw	a4,12(sp)
80007c12:	f04247b7          	lui	a5,0xf0424
80007c16:	00f71363          	bne	a4,a5,80007c1c <.L278>
        init_pwm1_pins();
80007c1a:	3c4d                	jal	800076cc <init_pwm1_pins>

80007c1c <.L278>:
    } else {
        ;
    }
}
80007c1c:	0001                	nop
80007c1e:	40f2                	lw	ra,28(sp)
80007c20:	6105                	addi	sp,sp,32
80007c22:	8082                	ret

Disassembly of section .text.init_qeiv2_ab_pins:

80007c24 <init_qeiv2_ab_pins>:
        init_qeiv2_qei0_uvw_pins();
    }
}

void init_qeiv2_ab_pins(QEIV2_Type *ptr)
{
80007c24:	1101                	addi	sp,sp,-32
80007c26:	ce06                	sw	ra,28(sp)
80007c28:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_QEI0) {
80007c2a:	4732                	lw	a4,12(sp)
80007c2c:	f04007b7          	lui	a5,0xf0400
80007c30:	00f71363          	bne	a4,a5,80007c36 <.L296>
        init_qeiv2_qei0_ab_pins();
80007c34:	3ce1                	jal	8000770c <init_qeiv2_qei0_ab_pins>

80007c36 <.L296>:
    }
}
80007c36:	0001                	nop
80007c38:	40f2                	lw	ra,28(sp)
80007c3a:	6105                	addi	sp,sp,32
80007c3c:	8082                	ret

Disassembly of section .text.uart_modem_config:

80007c3e <uart_modem_config>:
 *
 * @param [in] ptr UART base address
 * @param config Pointer to modem config struct
 */
static inline void uart_modem_config(UART_Type *ptr, uart_modem_config_t *config)
{
80007c3e:	1141                	addi	sp,sp,-16
80007c40:	c62a                	sw	a0,12(sp)
80007c42:	c42e                	sw	a1,8(sp)
    ptr->MCR = UART_MCR_AFE_SET(config->auto_flow_ctrl_en)
80007c44:	47a2                	lw	a5,8(sp)
80007c46:	0007c783          	lbu	a5,0(a5) # f0400000 <__AHB_SRAM_segment_end__+0x1f8000>
80007c4a:	0796                	slli	a5,a5,0x5
80007c4c:	0207f713          	andi	a4,a5,32
        | UART_MCR_LOOP_SET(config->loop_back_en)
80007c50:	47a2                	lw	a5,8(sp)
80007c52:	0017c783          	lbu	a5,1(a5)
80007c56:	0792                	slli	a5,a5,0x4
80007c58:	8bc1                	andi	a5,a5,16
80007c5a:	8f5d                	or	a4,a4,a5
        | UART_MCR_RTS_SET(!config->set_rts_high);
80007c5c:	47a2                	lw	a5,8(sp)
80007c5e:	0027c783          	lbu	a5,2(a5)
80007c62:	0017c793          	xori	a5,a5,1
80007c66:	0ff7f793          	zext.b	a5,a5
80007c6a:	0786                	slli	a5,a5,0x1
80007c6c:	8b89                	andi	a5,a5,2
80007c6e:	8f5d                	or	a4,a4,a5
    ptr->MCR = UART_MCR_AFE_SET(config->auto_flow_ctrl_en)
80007c70:	47b2                	lw	a5,12(sp)
80007c72:	db98                	sw	a4,48(a5)
}
80007c74:	0001                	nop
80007c76:	0141                	addi	sp,sp,16
80007c78:	8082                	ret

Disassembly of section .text.uart_disable_irq:

80007c7a <uart_disable_irq>:
 *
 * @param [in] ptr UART base address
 * @param irq_mask IRQ mask value to be disabled
 */
static inline void uart_disable_irq(UART_Type *ptr, uint32_t irq_mask)
{
80007c7a:	1141                	addi	sp,sp,-16
80007c7c:	c62a                	sw	a0,12(sp)
80007c7e:	c42e                	sw	a1,8(sp)
    ptr->IER &= ~irq_mask;
80007c80:	47b2                	lw	a5,12(sp)
80007c82:	53d8                	lw	a4,36(a5)
80007c84:	47a2                	lw	a5,8(sp)
80007c86:	fff7c793          	not	a5,a5
80007c8a:	8f7d                	and	a4,a4,a5
80007c8c:	47b2                	lw	a5,12(sp)
80007c8e:	d3d8                	sw	a4,36(a5)
}
80007c90:	0001                	nop
80007c92:	0141                	addi	sp,sp,16
80007c94:	8082                	ret

Disassembly of section .text.uart_enable_irq:

80007c96 <uart_enable_irq>:
 *
 * @param [in] ptr UART base address
 * @param irq_mask IRQ mask value to be enabled
 */
static inline void uart_enable_irq(UART_Type *ptr, uint32_t irq_mask)
{
80007c96:	1141                	addi	sp,sp,-16
80007c98:	c62a                	sw	a0,12(sp)
80007c9a:	c42e                	sw	a1,8(sp)
    ptr->IER |= irq_mask;
80007c9c:	47b2                	lw	a5,12(sp)
80007c9e:	53d8                	lw	a4,36(a5)
80007ca0:	47a2                	lw	a5,8(sp)
80007ca2:	8f5d                	or	a4,a4,a5
80007ca4:	47b2                	lw	a5,12(sp)
80007ca6:	d3d8                	sw	a4,36(a5)
}
80007ca8:	0001                	nop
80007caa:	0141                	addi	sp,sp,16
80007cac:	8082                	ret

Disassembly of section .text.uart_default_config:

80007cae <uart_default_config>:
{
80007cae:	1141                	addi	sp,sp,-16
80007cb0:	c62a                	sw	a0,12(sp)
80007cb2:	c42e                	sw	a1,8(sp)
    config->baudrate = 115200;
80007cb4:	47a2                	lw	a5,8(sp)
80007cb6:	6771                	lui	a4,0x1c
80007cb8:	20070713          	addi	a4,a4,512 # 1c200 <__AHB_SRAM_segment_size__+0x14200>
80007cbc:	c3d8                	sw	a4,4(a5)
    config->word_length = word_length_8_bits;
80007cbe:	47a2                	lw	a5,8(sp)
80007cc0:	470d                	li	a4,3
80007cc2:	00e784a3          	sb	a4,9(a5)
    config->parity = parity_none;
80007cc6:	47a2                	lw	a5,8(sp)
80007cc8:	00078523          	sb	zero,10(a5)
    config->num_of_stop_bits = stop_bits_1;
80007ccc:	47a2                	lw	a5,8(sp)
80007cce:	00078423          	sb	zero,8(a5)
    config->fifo_enable = true;
80007cd2:	47a2                	lw	a5,8(sp)
80007cd4:	4705                	li	a4,1
80007cd6:	00e78723          	sb	a4,14(a5)
    config->rx_fifo_level = uart_rx_fifo_trg_not_empty;
80007cda:	47a2                	lw	a5,8(sp)
80007cdc:	00078623          	sb	zero,12(a5)
    config->tx_fifo_level = uart_tx_fifo_trg_not_full;
80007ce0:	47a2                	lw	a5,8(sp)
80007ce2:	477d                	li	a4,31
80007ce4:	00e785a3          	sb	a4,11(a5)
    config->dma_enable = false;
80007ce8:	47a2                	lw	a5,8(sp)
80007cea:	000786a3          	sb	zero,13(a5)
    config->modem_config.auto_flow_ctrl_en = false;
80007cee:	47a2                	lw	a5,8(sp)
80007cf0:	000787a3          	sb	zero,15(a5)
    config->modem_config.loop_back_en = false;
80007cf4:	47a2                	lw	a5,8(sp)
80007cf6:	00078823          	sb	zero,16(a5)
    config->modem_config.set_rts_high = false;
80007cfa:	47a2                	lw	a5,8(sp)
80007cfc:	000788a3          	sb	zero,17(a5)
    config->rxidle_config.detect_enable = false;
80007d00:	47a2                	lw	a5,8(sp)
80007d02:	00078923          	sb	zero,18(a5)
    config->rxidle_config.detect_irq_enable = false;
80007d06:	47a2                	lw	a5,8(sp)
80007d08:	000789a3          	sb	zero,19(a5)
    config->rxidle_config.idle_cond = uart_rxline_idle_cond_rxline_logic_one;
80007d0c:	47a2                	lw	a5,8(sp)
80007d0e:	00078a23          	sb	zero,20(a5)
    config->rxidle_config.threshold = 10; /* 10-bit for typical UART configuration (8-N-1) */
80007d12:	47a2                	lw	a5,8(sp)
80007d14:	4729                	li	a4,10
80007d16:	00e78aa3          	sb	a4,21(a5)
    config->txidle_config.detect_enable = false;
80007d1a:	47a2                	lw	a5,8(sp)
80007d1c:	00078b23          	sb	zero,22(a5)
    config->txidle_config.detect_irq_enable = false;
80007d20:	47a2                	lw	a5,8(sp)
80007d22:	00078ba3          	sb	zero,23(a5)
    config->txidle_config.idle_cond = uart_rxline_idle_cond_rxline_logic_one;
80007d26:	47a2                	lw	a5,8(sp)
80007d28:	00078c23          	sb	zero,24(a5)
    config->txidle_config.threshold = 10; /* 10-bit for typical UART configuration (8-N-1) */
80007d2c:	47a2                	lw	a5,8(sp)
80007d2e:	4729                	li	a4,10
80007d30:	00e78ca3          	sb	a4,25(a5)
    config->rx_enable = true;
80007d34:	47a2                	lw	a5,8(sp)
80007d36:	4705                	li	a4,1
80007d38:	00e78d23          	sb	a4,26(a5)
}
80007d3c:	0001                	nop
80007d3e:	0141                	addi	sp,sp,16
80007d40:	8082                	ret

Disassembly of section .text.uart_calculate_baudrate:

80007d42 <uart_calculate_baudrate>:
{
80007d42:	711d                	addi	sp,sp,-96
80007d44:	ce86                	sw	ra,92(sp)
80007d46:	cca2                	sw	s0,88(sp)
80007d48:	caa6                	sw	s1,84(sp)
80007d4a:	c8ca                	sw	s2,80(sp)
80007d4c:	c6ce                	sw	s3,76(sp)
80007d4e:	c4d2                	sw	s4,72(sp)
80007d50:	c2d6                	sw	s5,68(sp)
80007d52:	c0da                	sw	s6,64(sp)
80007d54:	de5e                	sw	s7,60(sp)
80007d56:	dc62                	sw	s8,56(sp)
80007d58:	da66                	sw	s9,52(sp)
80007d5a:	c62a                	sw	a0,12(sp)
80007d5c:	c42e                	sw	a1,8(sp)
80007d5e:	c232                	sw	a2,4(sp)
80007d60:	c036                	sw	a3,0(sp)
    if ((div_out == NULL) || (!freq) || (!baudrate)
80007d62:	4692                	lw	a3,4(sp)
80007d64:	ca9d                	beqz	a3,80007d9a <.L6>
80007d66:	46b2                	lw	a3,12(sp)
80007d68:	ca8d                	beqz	a3,80007d9a <.L6>
80007d6a:	46a2                	lw	a3,8(sp)
80007d6c:	c69d                	beqz	a3,80007d9a <.L6>
            || (baudrate < HPM_UART_MINIMUM_BAUDRATE)
80007d6e:	4622                	lw	a2,8(sp)
80007d70:	0c700693          	li	a3,199
80007d74:	02c6f363          	bgeu	a3,a2,80007d9a <.L6>
            || (freq / HPM_UART_BAUDRATE_DIV_MIN < baudrate * HPM_UART_OSC_MIN)
80007d78:	46a2                	lw	a3,8(sp)
80007d7a:	068e                	slli	a3,a3,0x3
80007d7c:	4632                	lw	a2,12(sp)
80007d7e:	00d66e63          	bltu	a2,a3,80007d9a <.L6>
            || (freq / HPM_UART_BAUDRATE_DIV_MAX > (baudrate * HPM_UART_OSC_MAX))) {
80007d82:	4632                	lw	a2,12(sp)
80007d84:	800086b7          	lui	a3,0x80008
80007d88:	0685                	addi	a3,a3,1 # 80008001 <uart_init_rxline_idle_detection+0x1b>
80007d8a:	02d636b3          	mulhu	a3,a2,a3
80007d8e:	00f6d613          	srli	a2,a3,0xf
80007d92:	46a2                	lw	a3,8(sp)
80007d94:	0696                	slli	a3,a3,0x5
80007d96:	00c6f463          	bgeu	a3,a2,80007d9e <.L7>

80007d9a <.L6>:
        return 0;
80007d9a:	4781                	li	a5,0
80007d9c:	a2fd                	j	80007f8a <.L8>

80007d9e <.L7>:
    tmp = ((uint64_t)freq * HPM_UART_BAUDRATE_SCALE) / baudrate;
80007d9e:	46b2                	lw	a3,12(sp)
80007da0:	8736                	mv	a4,a3
80007da2:	4781                	li	a5,0
80007da4:	3e800693          	li	a3,1000
80007da8:	02d78633          	mul	a2,a5,a3
80007dac:	4681                	li	a3,0
80007dae:	02d706b3          	mul	a3,a4,a3
80007db2:	9636                	add	a2,a2,a3
80007db4:	3e800693          	li	a3,1000
80007db8:	02d705b3          	mul	a1,a4,a3
80007dbc:	02d738b3          	mulhu	a7,a4,a3
80007dc0:	882e                	mv	a6,a1
80007dc2:	011607b3          	add	a5,a2,a7
80007dc6:	88be                	mv	a7,a5
80007dc8:	47a2                	lw	a5,8(sp)
80007dca:	833e                	mv	t1,a5
80007dcc:	4381                	li	t2,0
80007dce:	861a                	mv	a2,t1
80007dd0:	869e                	mv	a3,t2
80007dd2:	8542                	mv	a0,a6
80007dd4:	85c6                	mv	a1,a7
80007dd6:	598010ef          	jal	8000936e <__udivdi3>
80007dda:	872a                	mv	a4,a0
80007ddc:	87ae                	mv	a5,a1
80007dde:	d03a                	sw	a4,32(sp)
80007de0:	d23e                	sw	a5,36(sp)
    for (osc = HPM_UART_OSC_MIN; osc <= UART_SOC_OVERSAMPLE_MAX; osc += 2) {
80007de2:	47a1                	li	a5,8
80007de4:	d63e                	sw	a5,44(sp)
80007de6:	aa61                	j	80007f7e <.L9>

80007de8 <.L21>:
        delta = 0;
80007de8:	d402                	sw	zero,40(sp)
        div = (uint32_t)((tmp + osc * (HPM_UART_BAUDRATE_SCALE / 2)) / (osc * HPM_UART_BAUDRATE_SCALE));
80007dea:	5732                	lw	a4,44(sp)
80007dec:	87ba                	mv	a5,a4
80007dee:	078a                	slli	a5,a5,0x2
80007df0:	97ba                	add	a5,a5,a4
80007df2:	00279713          	slli	a4,a5,0x2
80007df6:	97ba                	add	a5,a5,a4
80007df8:	00279713          	slli	a4,a5,0x2
80007dfc:	97ba                	add	a5,a5,a4
80007dfe:	078a                	slli	a5,a5,0x2
80007e00:	843e                	mv	s0,a5
80007e02:	4481                	li	s1,0
80007e04:	5602                	lw	a2,32(sp)
80007e06:	5692                	lw	a3,36(sp)
80007e08:	00c40733          	add	a4,s0,a2
80007e0c:	85ba                	mv	a1,a4
80007e0e:	0085b5b3          	sltu	a1,a1,s0
80007e12:	00d487b3          	add	a5,s1,a3
80007e16:	00f586b3          	add	a3,a1,a5
80007e1a:	87b6                	mv	a5,a3
80007e1c:	853a                	mv	a0,a4
80007e1e:	85be                	mv	a1,a5
80007e20:	5732                	lw	a4,44(sp)
80007e22:	87ba                	mv	a5,a4
80007e24:	078a                	slli	a5,a5,0x2
80007e26:	97ba                	add	a5,a5,a4
80007e28:	00279713          	slli	a4,a5,0x2
80007e2c:	97ba                	add	a5,a5,a4
80007e2e:	00279713          	slli	a4,a5,0x2
80007e32:	97ba                	add	a5,a5,a4
80007e34:	078e                	slli	a5,a5,0x3
80007e36:	8b3e                	mv	s6,a5
80007e38:	4b81                	li	s7,0
80007e3a:	865a                	mv	a2,s6
80007e3c:	86de                	mv	a3,s7
80007e3e:	530010ef          	jal	8000936e <__udivdi3>
80007e42:	872a                	mv	a4,a0
80007e44:	87ae                	mv	a5,a1
80007e46:	ce3a                	sw	a4,28(sp)
        if (div < HPM_UART_BAUDRATE_DIV_MIN || div > HPM_UART_BAUDRATE_DIV_MAX) {
80007e48:	47f2                	lw	a5,28(sp)
80007e4a:	12078463          	beqz	a5,80007f72 <.L24>
80007e4e:	4772                	lw	a4,28(sp)
80007e50:	67c1                	lui	a5,0x10
80007e52:	12f77063          	bgeu	a4,a5,80007f72 <.L24>
        if ((div * osc * HPM_UART_BAUDRATE_SCALE) > tmp) {
80007e56:	4772                	lw	a4,28(sp)
80007e58:	57b2                	lw	a5,44(sp)
80007e5a:	02f70733          	mul	a4,a4,a5
80007e5e:	87ba                	mv	a5,a4
80007e60:	078a                	slli	a5,a5,0x2
80007e62:	97ba                	add	a5,a5,a4
80007e64:	00279713          	slli	a4,a5,0x2
80007e68:	97ba                	add	a5,a5,a4
80007e6a:	00279713          	slli	a4,a5,0x2
80007e6e:	97ba                	add	a5,a5,a4
80007e70:	078e                	slli	a5,a5,0x3
80007e72:	893e                	mv	s2,a5
80007e74:	4981                	li	s3,0
80007e76:	5792                	lw	a5,36(sp)
80007e78:	874e                	mv	a4,s3
80007e7a:	00e7ea63          	bltu	a5,a4,80007e8e <.L22>
80007e7e:	5792                	lw	a5,36(sp)
80007e80:	874e                	mv	a4,s3
80007e82:	02e79a63          	bne	a5,a4,80007eb6 <.L13>
80007e86:	5782                	lw	a5,32(sp)
80007e88:	874a                	mv	a4,s2
80007e8a:	02e7f663          	bgeu	a5,a4,80007eb6 <.L13>

80007e8e <.L22>:
            delta = (uint32_t)((div * osc * HPM_UART_BAUDRATE_SCALE) - tmp);
80007e8e:	4772                	lw	a4,28(sp)
80007e90:	57b2                	lw	a5,44(sp)
80007e92:	02f70733          	mul	a4,a4,a5
80007e96:	87ba                	mv	a5,a4
80007e98:	078a                	slli	a5,a5,0x2
80007e9a:	97ba                	add	a5,a5,a4
80007e9c:	00279713          	slli	a4,a5,0x2
80007ea0:	97ba                	add	a5,a5,a4
80007ea2:	00279713          	slli	a4,a5,0x2
80007ea6:	97ba                	add	a5,a5,a4
80007ea8:	078e                	slli	a5,a5,0x3
80007eaa:	873e                	mv	a4,a5
80007eac:	5782                	lw	a5,32(sp)
80007eae:	40f707b3          	sub	a5,a4,a5
80007eb2:	d43e                	sw	a5,40(sp)
80007eb4:	a8b9                	j	80007f12 <.L15>

80007eb6 <.L13>:
        } else if ((div * osc * HPM_UART_BAUDRATE_SCALE) < tmp) {
80007eb6:	4772                	lw	a4,28(sp)
80007eb8:	57b2                	lw	a5,44(sp)
80007eba:	02f70733          	mul	a4,a4,a5
80007ebe:	87ba                	mv	a5,a4
80007ec0:	078a                	slli	a5,a5,0x2
80007ec2:	97ba                	add	a5,a5,a4
80007ec4:	00279713          	slli	a4,a5,0x2
80007ec8:	97ba                	add	a5,a5,a4
80007eca:	00279713          	slli	a4,a5,0x2
80007ece:	97ba                	add	a5,a5,a4
80007ed0:	078e                	slli	a5,a5,0x3
80007ed2:	8a3e                	mv	s4,a5
80007ed4:	4a81                	li	s5,0
80007ed6:	5792                	lw	a5,36(sp)
80007ed8:	8756                	mv	a4,s5
80007eda:	00f76a63          	bltu	a4,a5,80007eee <.L23>
80007ede:	5792                	lw	a5,36(sp)
80007ee0:	8756                	mv	a4,s5
80007ee2:	02e79863          	bne	a5,a4,80007f12 <.L15>
80007ee6:	5782                	lw	a5,32(sp)
80007ee8:	8752                	mv	a4,s4
80007eea:	02f77463          	bgeu	a4,a5,80007f12 <.L15>

80007eee <.L23>:
            delta = (uint32_t)(tmp - (div * osc * HPM_UART_BAUDRATE_SCALE));
80007eee:	5682                	lw	a3,32(sp)
80007ef0:	4772                	lw	a4,28(sp)
80007ef2:	57b2                	lw	a5,44(sp)
80007ef4:	02f70733          	mul	a4,a4,a5
80007ef8:	87ba                	mv	a5,a4
80007efa:	078a                	slli	a5,a5,0x2
80007efc:	97ba                	add	a5,a5,a4
80007efe:	00279713          	slli	a4,a5,0x2
80007f02:	97ba                	add	a5,a5,a4
80007f04:	00279713          	slli	a4,a5,0x2
80007f08:	97ba                	add	a5,a5,a4
80007f0a:	078e                	slli	a5,a5,0x3
80007f0c:	40f687b3          	sub	a5,a3,a5
80007f10:	d43e                	sw	a5,40(sp)

80007f12 <.L15>:
        if (delta && (((delta * 100) / tmp) > HPM_UART_BAUDRATE_TOLERANCE)) {
80007f12:	57a2                	lw	a5,40(sp)
80007f14:	cb95                	beqz	a5,80007f48 <.L17>
80007f16:	5722                	lw	a4,40(sp)
80007f18:	87ba                	mv	a5,a4
80007f1a:	078a                	slli	a5,a5,0x2
80007f1c:	97ba                	add	a5,a5,a4
80007f1e:	00279713          	slli	a4,a5,0x2
80007f22:	97ba                	add	a5,a5,a4
80007f24:	078a                	slli	a5,a5,0x2
80007f26:	8c3e                	mv	s8,a5
80007f28:	4c81                	li	s9,0
80007f2a:	5602                	lw	a2,32(sp)
80007f2c:	5692                	lw	a3,36(sp)
80007f2e:	8562                	mv	a0,s8
80007f30:	85e6                	mv	a1,s9
80007f32:	43c010ef          	jal	8000936e <__udivdi3>
80007f36:	872a                	mv	a4,a0
80007f38:	87ae                	mv	a5,a1
80007f3a:	86be                	mv	a3,a5
80007f3c:	ee8d                	bnez	a3,80007f76 <.L25>
80007f3e:	86be                	mv	a3,a5
80007f40:	e681                	bnez	a3,80007f48 <.L17>
80007f42:	478d                	li	a5,3
80007f44:	02e7e963          	bltu	a5,a4,80007f76 <.L25>

80007f48 <.L17>:
            *div_out = div;
80007f48:	47f2                	lw	a5,28(sp)
80007f4a:	0807c733          	zext.h	a4,a5
80007f4e:	4792                	lw	a5,4(sp)
80007f50:	00e79023          	sh	a4,0(a5) # 10000 <__AHB_SRAM_segment_size__+0x8000>
            *osc_out = (osc == HPM_UART_OSC_MAX) ? 0 : osc; /* osc == 0 in bitfield, oversample rate is 32 */
80007f54:	5732                	lw	a4,44(sp)
80007f56:	02000793          	li	a5,32
80007f5a:	00f70663          	beq	a4,a5,80007f66 <.L19>
80007f5e:	57b2                	lw	a5,44(sp)
80007f60:	0ff7f793          	zext.b	a5,a5
80007f64:	a011                	j	80007f68 <.L20>

80007f66 <.L19>:
80007f66:	4781                	li	a5,0

80007f68 <.L20>:
80007f68:	4702                	lw	a4,0(sp)
80007f6a:	00f70023          	sb	a5,0(a4)
            return true;
80007f6e:	4785                	li	a5,1
80007f70:	a829                	j	80007f8a <.L8>

80007f72 <.L24>:
            continue;
80007f72:	0001                	nop
80007f74:	a011                	j	80007f78 <.L12>

80007f76 <.L25>:
            continue;
80007f76:	0001                	nop

80007f78 <.L12>:
    for (osc = HPM_UART_OSC_MIN; osc <= UART_SOC_OVERSAMPLE_MAX; osc += 2) {
80007f78:	57b2                	lw	a5,44(sp)
80007f7a:	0789                	addi	a5,a5,2
80007f7c:	d63e                	sw	a5,44(sp)

80007f7e <.L9>:
80007f7e:	5732                	lw	a4,44(sp)
80007f80:	02000793          	li	a5,32
80007f84:	e6e7f2e3          	bgeu	a5,a4,80007de8 <.L21>
    return false;
80007f88:	4781                	li	a5,0

80007f8a <.L8>:
}
80007f8a:	853e                	mv	a0,a5
80007f8c:	40f6                	lw	ra,92(sp)
80007f8e:	4466                	lw	s0,88(sp)
80007f90:	44d6                	lw	s1,84(sp)
80007f92:	4946                	lw	s2,80(sp)
80007f94:	49b6                	lw	s3,76(sp)
80007f96:	4a26                	lw	s4,72(sp)
80007f98:	4a96                	lw	s5,68(sp)
80007f9a:	4b06                	lw	s6,64(sp)
80007f9c:	5bf2                	lw	s7,60(sp)
80007f9e:	5c62                	lw	s8,56(sp)
80007fa0:	5cd2                	lw	s9,52(sp)
80007fa2:	6125                	addi	sp,sp,96
80007fa4:	8082                	ret

Disassembly of section .text.uart_flush:

80007fa6 <uart_flush>:
{
80007fa6:	1101                	addi	sp,sp,-32
80007fa8:	c62a                	sw	a0,12(sp)
    uint32_t retry = 0;
80007faa:	ce02                	sw	zero,28(sp)
    while (!(ptr->LSR & UART_LSR_TEMT_MASK)) {
80007fac:	a811                	j	80007fc0 <.L60>

80007fae <.L63>:
        if (retry > HPM_UART_DRV_RETRY_COUNT) {
80007fae:	4772                	lw	a4,28(sp)
80007fb0:	6785                	lui	a5,0x1
80007fb2:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80007fb6:	00e7eb63          	bltu	a5,a4,80007fcc <.L66>
        retry++;
80007fba:	47f2                	lw	a5,28(sp)
80007fbc:	0785                	addi	a5,a5,1
80007fbe:	ce3e                	sw	a5,28(sp)

80007fc0 <.L60>:
    while (!(ptr->LSR & UART_LSR_TEMT_MASK)) {
80007fc0:	47b2                	lw	a5,12(sp)
80007fc2:	5bdc                	lw	a5,52(a5)
80007fc4:	0407f793          	andi	a5,a5,64
80007fc8:	d3fd                	beqz	a5,80007fae <.L63>
80007fca:	a011                	j	80007fce <.L62>

80007fcc <.L66>:
            break;
80007fcc:	0001                	nop

80007fce <.L62>:
    if (retry > HPM_UART_DRV_RETRY_COUNT) {
80007fce:	4772                	lw	a4,28(sp)
80007fd0:	6785                	lui	a5,0x1
80007fd2:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80007fd6:	00e7f463          	bgeu	a5,a4,80007fde <.L64>
        return status_timeout;
80007fda:	478d                	li	a5,3
80007fdc:	a011                	j	80007fe0 <.L65>

80007fde <.L64>:
    return status_success;
80007fde:	4781                	li	a5,0

80007fe0 <.L65>:
}
80007fe0:	853e                	mv	a0,a5
80007fe2:	6105                	addi	sp,sp,32
80007fe4:	8082                	ret

Disassembly of section .text.uart_init_rxline_idle_detection:

80007fe6 <uart_init_rxline_idle_detection>:
{
80007fe6:	1101                	addi	sp,sp,-32
80007fe8:	ce06                	sw	ra,28(sp)
80007fea:	c62a                	sw	a0,12(sp)
80007fec:	c42e                	sw	a1,8(sp)
    ptr->IDLE_CFG &= ~(UART_IDLE_CFG_RX_IDLE_EN_MASK
80007fee:	47b2                	lw	a5,12(sp)
80007ff0:	43dc                	lw	a5,4(a5)
80007ff2:	c007f713          	andi	a4,a5,-1024
80007ff6:	47b2                	lw	a5,12(sp)
80007ff8:	c3d8                	sw	a4,4(a5)
    ptr->IDLE_CFG |= UART_IDLE_CFG_RX_IDLE_EN_SET(rxidle_config.detect_enable)
80007ffa:	47b2                	lw	a5,12(sp)
80007ffc:	43d8                	lw	a4,4(a5)
80007ffe:	00814783          	lbu	a5,8(sp)
80008002:	07a2                	slli	a5,a5,0x8
80008004:	1007f793          	andi	a5,a5,256
                    | UART_IDLE_CFG_RX_IDLE_THR_SET(rxidle_config.threshold)
80008008:	00b14683          	lbu	a3,11(sp)
8000800c:	8edd                	or	a3,a3,a5
                    | UART_IDLE_CFG_RX_IDLE_COND_SET(rxidle_config.idle_cond);
8000800e:	00a14783          	lbu	a5,10(sp)
80008012:	07a6                	slli	a5,a5,0x9
80008014:	2007f793          	andi	a5,a5,512
80008018:	8fd5                	or	a5,a5,a3
    ptr->IDLE_CFG |= UART_IDLE_CFG_RX_IDLE_EN_SET(rxidle_config.detect_enable)
8000801a:	8f5d                	or	a4,a4,a5
8000801c:	47b2                	lw	a5,12(sp)
8000801e:	c3d8                	sw	a4,4(a5)
    if (rxidle_config.detect_irq_enable) {
80008020:	00914783          	lbu	a5,9(sp)
80008024:	c791                	beqz	a5,80008030 <.L93>
        uart_enable_irq(ptr, uart_intr_rx_line_idle);
80008026:	800005b7          	lui	a1,0x80000
8000802a:	4532                	lw	a0,12(sp)
8000802c:	31ad                	jal	80007c96 <uart_enable_irq>
8000802e:	a029                	j	80008038 <.L94>

80008030 <.L93>:
        uart_disable_irq(ptr, uart_intr_rx_line_idle);
80008030:	800005b7          	lui	a1,0x80000
80008034:	4532                	lw	a0,12(sp)
80008036:	3191                	jal	80007c7a <uart_disable_irq>

80008038 <.L94>:
    return status_success;
80008038:	4781                	li	a5,0
}
8000803a:	853e                	mv	a0,a5
8000803c:	40f2                	lw	ra,28(sp)
8000803e:	6105                	addi	sp,sp,32
80008040:	8082                	ret

Disassembly of section .text.write_pmp_cfg:

80008042 <write_pmp_cfg>:
{
80008042:	1141                	addi	sp,sp,-16
80008044:	c62a                	sw	a0,12(sp)
80008046:	c42e                	sw	a1,8(sp)
    switch (idx) {
80008048:	4722                	lw	a4,8(sp)
8000804a:	478d                	li	a5,3
8000804c:	04f70163          	beq	a4,a5,8000808e <.L11>
80008050:	4722                	lw	a4,8(sp)
80008052:	478d                	li	a5,3
80008054:	04e7e163          	bltu	a5,a4,80008096 <.L17>
80008058:	4722                	lw	a4,8(sp)
8000805a:	4789                	li	a5,2
8000805c:	02f70563          	beq	a4,a5,80008086 <.L13>
80008060:	4722                	lw	a4,8(sp)
80008062:	4789                	li	a5,2
80008064:	02e7e963          	bltu	a5,a4,80008096 <.L17>
80008068:	47a2                	lw	a5,8(sp)
8000806a:	c791                	beqz	a5,80008076 <.L14>
8000806c:	4722                	lw	a4,8(sp)
8000806e:	4785                	li	a5,1
80008070:	00f70763          	beq	a4,a5,8000807e <.L15>
        break;
80008074:	a00d                	j	80008096 <.L17>

80008076 <.L14>:
        write_csr(CSR_PMPCFG0, value);
80008076:	47b2                	lw	a5,12(sp)
80008078:	3a079073          	csrw	pmpcfg0,a5
        break;
8000807c:	a831                	j	80008098 <.L16>

8000807e <.L15>:
        write_csr(CSR_PMPCFG1, value);
8000807e:	47b2                	lw	a5,12(sp)
80008080:	3a179073          	csrw	pmpcfg1,a5
        break;
80008084:	a811                	j	80008098 <.L16>

80008086 <.L13>:
        write_csr(CSR_PMPCFG2, value);
80008086:	47b2                	lw	a5,12(sp)
80008088:	3a279073          	csrw	pmpcfg2,a5
        break;
8000808c:	a031                	j	80008098 <.L16>

8000808e <.L11>:
        write_csr(CSR_PMPCFG3, value);
8000808e:	47b2                	lw	a5,12(sp)
80008090:	3a379073          	csrw	pmpcfg3,a5
        break;
80008094:	a011                	j	80008098 <.L16>

80008096 <.L17>:
        break;
80008096:	0001                	nop

80008098 <.L16>:
}
80008098:	0001                	nop
8000809a:	0141                	addi	sp,sp,16
8000809c:	8082                	ret

Disassembly of section .text.write_pma_cfg:

8000809e <write_pma_cfg>:
{
8000809e:	1141                	addi	sp,sp,-16
800080a0:	c62a                	sw	a0,12(sp)
800080a2:	c42e                	sw	a1,8(sp)
    switch (idx) {
800080a4:	4722                	lw	a4,8(sp)
800080a6:	478d                	li	a5,3
800080a8:	04f70163          	beq	a4,a5,800080ea <.L82>
800080ac:	4722                	lw	a4,8(sp)
800080ae:	478d                	li	a5,3
800080b0:	04e7e163          	bltu	a5,a4,800080f2 <.L88>
800080b4:	4722                	lw	a4,8(sp)
800080b6:	4789                	li	a5,2
800080b8:	02f70563          	beq	a4,a5,800080e2 <.L84>
800080bc:	4722                	lw	a4,8(sp)
800080be:	4789                	li	a5,2
800080c0:	02e7e963          	bltu	a5,a4,800080f2 <.L88>
800080c4:	47a2                	lw	a5,8(sp)
800080c6:	c791                	beqz	a5,800080d2 <.L85>
800080c8:	4722                	lw	a4,8(sp)
800080ca:	4785                	li	a5,1
800080cc:	00f70763          	beq	a4,a5,800080da <.L86>
        break;
800080d0:	a00d                	j	800080f2 <.L88>

800080d2 <.L85>:
        write_csr(CSR_PMACFG0, value);
800080d2:	47b2                	lw	a5,12(sp)
800080d4:	bc079073          	csrw	0xbc0,a5
        break;
800080d8:	a831                	j	800080f4 <.L87>

800080da <.L86>:
        write_csr(CSR_PMACFG1, value);
800080da:	47b2                	lw	a5,12(sp)
800080dc:	bc179073          	csrw	0xbc1,a5
        break;
800080e0:	a811                	j	800080f4 <.L87>

800080e2 <.L84>:
        write_csr(CSR_PMACFG2, value);
800080e2:	47b2                	lw	a5,12(sp)
800080e4:	bc279073          	csrw	0xbc2,a5
        break;
800080e8:	a031                	j	800080f4 <.L87>

800080ea <.L82>:
        write_csr(CSR_PMACFG3, value);
800080ea:	47b2                	lw	a5,12(sp)
800080ec:	bc379073          	csrw	0xbc3,a5
        break;
800080f0:	a011                	j	800080f4 <.L87>

800080f2 <.L88>:
        break;
800080f2:	0001                	nop

800080f4 <.L87>:
}
800080f4:	0001                	nop
800080f6:	0141                	addi	sp,sp,16
800080f8:	8082                	ret

Disassembly of section .text.pmp_config:

800080fa <pmp_config>:

    return status;
}

hpm_stat_t pmp_config(const pmp_entry_t *entry, uint32_t num_of_entries)
{
800080fa:	7139                	addi	sp,sp,-64
800080fc:	de06                	sw	ra,60(sp)
800080fe:	c62a                	sw	a0,12(sp)
80008100:	c42e                	sw	a1,8(sp)
    hpm_stat_t status = status_invalid_argument;
80008102:	4789                	li	a5,2
80008104:	d63e                	sw	a5,44(sp)
    do {
        HPM_BREAK_IF((entry == NULL) || (num_of_entries < 1U) || (num_of_entries > PMP_ENTRY_MAX));
80008106:	47b2                	lw	a5,12(sp)
80008108:	0e078463          	beqz	a5,800081f0 <.L142>
8000810c:	47a2                	lw	a5,8(sp)
8000810e:	c3ed                	beqz	a5,800081f0 <.L142>
80008110:	4722                	lw	a4,8(sp)
80008112:	47c1                	li	a5,16
80008114:	0ce7ee63          	bltu	a5,a4,800081f0 <.L142>

        status = status_success;
80008118:	d602                	sw	zero,44(sp)

8000811a <.LBB47>:
        for (uint32_t i = 0; i < num_of_entries; i++) {
8000811a:	d402                	sw	zero,40(sp)
8000811c:	a0d1                	j	800081e0 <.L143>

8000811e <.L146>:
            uint32_t idx = i / 4;
8000811e:	57a2                	lw	a5,40(sp)
80008120:	8389                	srli	a5,a5,0x2
80008122:	d23e                	sw	a5,36(sp)
            uint32_t offset = (i * 8) & 0x1F;
80008124:	57a2                	lw	a5,40(sp)
80008126:	078e                	slli	a5,a5,0x3
80008128:	8be1                	andi	a5,a5,24
8000812a:	d03e                	sw	a5,32(sp)
            uint32_t pmp_cfg = read_pmp_cfg(idx);
8000812c:	5512                	lw	a0,36(sp)
8000812e:	e93fc0ef          	jal	80004fc0 <read_pmp_cfg>
80008132:	ce2a                	sw	a0,28(sp)

            /* Check if the PMP entry is locked */
            uint32_t pmpi_cfg = (pmp_cfg & (0xFFUL << offset)) >> offset;
80008134:	5782                	lw	a5,32(sp)
80008136:	0ff00713          	li	a4,255
8000813a:	00f71733          	sll	a4,a4,a5
8000813e:	47f2                	lw	a5,28(sp)
80008140:	8f7d                	and	a4,a4,a5
80008142:	5782                	lw	a5,32(sp)
80008144:	00f757b3          	srl	a5,a4,a5
80008148:	cc3e                	sw	a5,24(sp)
            if ((pmpi_cfg & PMP_REG_LOCK_MASK) != 0) {
8000814a:	47e2                	lw	a5,24(sp)
8000814c:	0807f793          	andi	a5,a5,128
80008150:	c781                	beqz	a5,80008158 <.L144>
                status = status_fail;
80008152:	4785                	li	a5,1
80008154:	d63e                	sw	a5,44(sp)
                break;
80008156:	a849                	j	800081e8 <.L145>

80008158 <.L144>:
            }

            pmp_cfg &= ~(0xFFUL << offset);
80008158:	5782                	lw	a5,32(sp)
8000815a:	0ff00713          	li	a4,255
8000815e:	00f717b3          	sll	a5,a4,a5
80008162:	fff7c793          	not	a5,a5
80008166:	4772                	lw	a4,28(sp)
80008168:	8ff9                	and	a5,a5,a4
8000816a:	ce3e                	sw	a5,28(sp)
            pmp_cfg |= ((uint32_t)entry->pmp_cfg.val) << offset;
8000816c:	47b2                	lw	a5,12(sp)
8000816e:	0007c783          	lbu	a5,0(a5)
80008172:	873e                	mv	a4,a5
80008174:	5782                	lw	a5,32(sp)
80008176:	00f717b3          	sll	a5,a4,a5
8000817a:	4772                	lw	a4,28(sp)
8000817c:	8fd9                	or	a5,a5,a4
8000817e:	ce3e                	sw	a5,28(sp)
            write_pmp_addr(entry->pmp_addr, i);
80008180:	47b2                	lw	a5,12(sp)
80008182:	43dc                	lw	a5,4(a5)
80008184:	55a2                	lw	a1,40(sp)
80008186:	853e                	mv	a0,a5
80008188:	ea7fc0ef          	jal	8000502e <write_pmp_addr>
            write_pmp_cfg(pmp_cfg, idx);
8000818c:	5592                	lw	a1,36(sp)
8000818e:	4572                	lw	a0,28(sp)
80008190:	3d4d                	jal	80008042 <write_pmp_cfg>
#if (!defined(PMP_SUPPORT_PMA)) || (defined(PMP_SUPPORT_PMA) && (PMP_SUPPORT_PMA == 1))
            uint32_t pma_cfg = read_pma_cfg(idx);
80008192:	5512                	lw	a0,36(sp)
80008194:	f41fc0ef          	jal	800050d4 <read_pma_cfg>
80008198:	ca2a                	sw	a0,20(sp)
            pma_cfg &= ~(0xFFUL << offset);
8000819a:	5782                	lw	a5,32(sp)
8000819c:	0ff00713          	li	a4,255
800081a0:	00f717b3          	sll	a5,a4,a5
800081a4:	fff7c793          	not	a5,a5
800081a8:	4752                	lw	a4,20(sp)
800081aa:	8ff9                	and	a5,a5,a4
800081ac:	ca3e                	sw	a5,20(sp)
            pma_cfg |= ((uint32_t)entry->pma_cfg.val) << offset;
800081ae:	47b2                	lw	a5,12(sp)
800081b0:	0087c783          	lbu	a5,8(a5)
800081b4:	873e                	mv	a4,a5
800081b6:	5782                	lw	a5,32(sp)
800081b8:	00f717b3          	sll	a5,a4,a5
800081bc:	4752                	lw	a4,20(sp)
800081be:	8fd9                	or	a5,a5,a4
800081c0:	ca3e                	sw	a5,20(sp)
            write_pma_cfg(pma_cfg, idx);
800081c2:	5592                	lw	a1,36(sp)
800081c4:	4552                	lw	a0,20(sp)
800081c6:	3de1                	jal	8000809e <write_pma_cfg>
            write_pma_addr(entry->pma_addr, i);
800081c8:	47b2                	lw	a5,12(sp)
800081ca:	47dc                	lw	a5,12(a5)
800081cc:	55a2                	lw	a1,40(sp)
800081ce:	853e                	mv	a0,a5
800081d0:	f73fc0ef          	jal	80005142 <write_pma_addr>
#endif
            ++entry;
800081d4:	47b2                	lw	a5,12(sp)
800081d6:	07c1                	addi	a5,a5,16
800081d8:	c63e                	sw	a5,12(sp)

800081da <.LBE48>:
        for (uint32_t i = 0; i < num_of_entries; i++) {
800081da:	57a2                	lw	a5,40(sp)
800081dc:	0785                	addi	a5,a5,1
800081de:	d43e                	sw	a5,40(sp)

800081e0 <.L143>:
800081e0:	5722                	lw	a4,40(sp)
800081e2:	47a2                	lw	a5,8(sp)
800081e4:	f2f76de3          	bltu	a4,a5,8000811e <.L146>

800081e8 <.L145>:
        }

        /* Only call fencei if all entries were configured successfully */
        if (status == status_success) {
800081e8:	57b2                	lw	a5,44(sp)
800081ea:	e399                	bnez	a5,800081f0 <.L142>
            fencei();
800081ec:	0000100f          	fence.i

800081f0 <.L142>:
        }

    } while (false);

    return status;
800081f0:	57b2                	lw	a5,44(sp)
}
800081f2:	853e                	mv	a0,a5
800081f4:	50f2                	lw	ra,60(sp)
800081f6:	6121                	addi	sp,sp,64
800081f8:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_lock:

800081fa <pwmv2_shadow_register_lock>:
{
800081fa:	1141                	addi	sp,sp,-16
800081fc:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
800081fe:	47b2                	lw	a5,12(sp)
80008200:	5ff8                	lw	a4,124(a5)
80008202:	800007b7          	lui	a5,0x80000
80008206:	8f5d                	or	a4,a4,a5
80008208:	47b2                	lw	a5,12(sp)
8000820a:	dff8                	sw	a4,124(a5)
}
8000820c:	0001                	nop
8000820e:	0141                	addi	sp,sp,16
80008210:	8082                	ret

Disassembly of section .text.pwmv2_set_shadow_val:

80008212 <pwmv2_set_shadow_val>:
{
80008212:	1141                	addi	sp,sp,-16
80008214:	c62a                	sw	a0,12(sp)
80008216:	87ae                	mv	a5,a1
80008218:	c232                	sw	a2,4(sp)
8000821a:	00f105a3          	sb	a5,11(sp)
8000821e:	87b6                	mv	a5,a3
80008220:	00f10523          	sb	a5,10(sp)
80008224:	87ba                	mv	a5,a4
80008226:	00f104a3          	sb	a5,9(sp)
    pwm_x->SHADOW_VAL[index] = PWMV2_SHADOW_VAL_VALUE_SET(((value << 8) | (enable_half_cycle << 7) | (high_resolution_tick)));
8000822a:	4792                	lw	a5,4(sp)
8000822c:	00879713          	slli	a4,a5,0x8
80008230:	00914783          	lbu	a5,9(sp)
80008234:	079e                	slli	a5,a5,0x7
80008236:	00f766b3          	or	a3,a4,a5
8000823a:	00a14703          	lbu	a4,10(sp)
8000823e:	00b14783          	lbu	a5,11(sp)
80008242:	8f55                	or	a4,a4,a3
80008244:	46b2                	lw	a3,12(sp)
80008246:	078a                	slli	a5,a5,0x2
80008248:	97b6                	add	a5,a5,a3
8000824a:	c798                	sw	a4,8(a5)
}
8000824c:	0001                	nop
8000824e:	0141                	addi	sp,sp,16
80008250:	8082                	ret

Disassembly of section .text.pwmv2_set_dead_area_hrpwm:

80008252 <pwmv2_set_dead_area_hrpwm>:
{
80008252:	1141                	addi	sp,sp,-16
80008254:	c62a                	sw	a0,12(sp)
80008256:	87ae                	mv	a5,a1
80008258:	8736                	mv	a4,a3
8000825a:	00f105a3          	sb	a5,11(sp)
8000825e:	87b2                	mv	a5,a2
80008260:	00f11423          	sh	a5,8(sp)
80008264:	87ba                	mv	a5,a4
80008266:	00f10523          	sb	a5,10(sp)
    pwm_x->PWM[chn].DEAD_AREA = PWMV2_PWM_DEAD_AREA_DEAD_AREA_SET(((uint32_t)dead_cycle << 8) | dead_hrpwm);
8000826a:	00815783          	lhu	a5,8(sp)
8000826e:	00879713          	slli	a4,a5,0x8
80008272:	00a14783          	lbu	a5,10(sp)
80008276:	00f766b3          	or	a3,a4,a5
8000827a:	00b14783          	lbu	a5,11(sp)
8000827e:	01000737          	lui	a4,0x1000
80008282:	177d                	addi	a4,a4,-1 # ffffff <__FLASH_segment_size__+0x2fff>
80008284:	8f75                	and	a4,a4,a3
80008286:	46b2                	lw	a3,12(sp)
80008288:	07c1                	addi	a5,a5,16 # 80000010 <_extram_size+0x7e000010>
8000828a:	0792                	slli	a5,a5,0x4
8000828c:	97b6                	add	a5,a5,a3
8000828e:	c798                	sw	a4,8(a5)
}
80008290:	0001                	nop
80008292:	0141                	addi	sp,sp,16
80008294:	8082                	ret

Disassembly of section .text.pwmv2_deinit:

80008296 <pwmv2_deinit>:
{
80008296:	1101                	addi	sp,sp,-32
80008298:	c62a                	sw	a0,12(sp)
    pwm_x->IRQ_EN_CMP = 0;
8000829a:	47b2                	lw	a5,12(sp)
8000829c:	4207a823          	sw	zero,1072(a5)
    pwm_x->IRQ_EN_RELOAD = 0;
800082a0:	47b2                	lw	a5,12(sp)
800082a2:	4207aa23          	sw	zero,1076(a5)
    pwm_x->IRQ_EN_CAP_POS = 0;
800082a6:	47b2                	lw	a5,12(sp)
800082a8:	4207ac23          	sw	zero,1080(a5)
    pwm_x->IRQ_EN_CAP_NEG = 0;
800082ac:	47b2                	lw	a5,12(sp)
800082ae:	4207ae23          	sw	zero,1084(a5)
    pwm_x->IRQ_EN_FAULT = 0;
800082b2:	47b2                	lw	a5,12(sp)
800082b4:	4407a023          	sw	zero,1088(a5)
    pwm_x->IRQ_EN_BURSTEND = 0;
800082b8:	47b2                	lw	a5,12(sp)
800082ba:	4407a223          	sw	zero,1092(a5)
    pwm_x->IRQ_EN = 0;
800082be:	47b2                	lw	a5,12(sp)
800082c0:	4007a223          	sw	zero,1028(a5)
    pwm_x->DMA_EN = 0;
800082c4:	47b2                	lw	a5,12(sp)
800082c6:	4807a023          	sw	zero,1152(a5)
    pwm_x->IRQ_STS = pwm_x->IRQ_STS;
800082ca:	47b2                	lw	a5,12(sp)
800082cc:	4007a703          	lw	a4,1024(a5)
800082d0:	47b2                	lw	a5,12(sp)
800082d2:	40e7a023          	sw	a4,1024(a5)
    pwm_x->IRQ_STS_CMP = pwm_x->IRQ_STS_CMP;
800082d6:	47b2                	lw	a5,12(sp)
800082d8:	4107a703          	lw	a4,1040(a5)
800082dc:	47b2                	lw	a5,12(sp)
800082de:	40e7a823          	sw	a4,1040(a5)
    pwm_x->IRQ_STS_RELOAD = pwm_x->IRQ_STS_RELOAD;
800082e2:	47b2                	lw	a5,12(sp)
800082e4:	4147a703          	lw	a4,1044(a5)
800082e8:	47b2                	lw	a5,12(sp)
800082ea:	40e7aa23          	sw	a4,1044(a5)
    pwm_x->IRQ_STS_CAP_POS = pwm_x->IRQ_STS_CAP_POS;
800082ee:	47b2                	lw	a5,12(sp)
800082f0:	4187a703          	lw	a4,1048(a5)
800082f4:	47b2                	lw	a5,12(sp)
800082f6:	40e7ac23          	sw	a4,1048(a5)
    pwm_x->IRQ_STS_CAP_NEG = pwm_x->IRQ_STS_CAP_NEG;
800082fa:	47b2                	lw	a5,12(sp)
800082fc:	41c7a703          	lw	a4,1052(a5)
80008300:	47b2                	lw	a5,12(sp)
80008302:	40e7ae23          	sw	a4,1052(a5)
    pwm_x->IRQ_STS_FAULT = pwm_x->IRQ_STS_FAULT;
80008306:	47b2                	lw	a5,12(sp)
80008308:	4207a703          	lw	a4,1056(a5)
8000830c:	47b2                	lw	a5,12(sp)
8000830e:	42e7a023          	sw	a4,1056(a5)
    pwm_x->IRQ_STS_BURSTEND = pwm_x->IRQ_STS_BURSTEND;
80008312:	47b2                	lw	a5,12(sp)
80008314:	4247a703          	lw	a4,1060(a5)
80008318:	47b2                	lw	a5,12(sp)
8000831a:	42e7a223          	sw	a4,1060(a5)
    pwm_x->GLB_CTRL = 0;
8000831e:	47b2                	lw	a5,12(sp)
80008320:	1e07a823          	sw	zero,496(a5)
    pwm_x->GLB_CTRL2 = 0;
80008324:	47b2                	lw	a5,12(sp)
80008326:	1e07aa23          	sw	zero,500(a5)
    pwm_x->CNT_GLBCFG = 0;
8000832a:	47b2                	lw	a5,12(sp)
8000832c:	5407a023          	sw	zero,1344(a5)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_RESET_MASK;
80008330:	47b2                	lw	a5,12(sp)
80008332:	5407a703          	lw	a4,1344(a5)
80008336:	6785                	lui	a5,0x1
80008338:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
8000833c:	8f5d                	or	a4,a4,a5
8000833e:	47b2                	lw	a5,12(sp)
80008340:	54e7a023          	sw	a4,1344(a5)

80008344 <.LBB2>:
    for (uint8_t i = 0; i < PWM_SOC_CMP_MAX_COUNT; i++) {
80008344:	00010fa3          	sb	zero,31(sp)
80008348:	a839                	j	80008366 <.L12>

8000834a <.L13>:
        pwm_x->CMP[i].CFG = 0;
8000834a:	01f14783          	lbu	a5,31(sp)
8000834e:	4732                	lw	a4,12(sp)
80008350:	08078793          	addi	a5,a5,128
80008354:	0792                	slli	a5,a5,0x4
80008356:	97ba                	add	a5,a5,a4
80008358:	0007a023          	sw	zero,0(a5)
    for (uint8_t i = 0; i < PWM_SOC_CMP_MAX_COUNT; i++) {
8000835c:	01f14783          	lbu	a5,31(sp)
80008360:	0785                	addi	a5,a5,1
80008362:	00f10fa3          	sb	a5,31(sp)

80008366 <.L12>:
80008366:	01f14703          	lbu	a4,31(sp)
8000836a:	47dd                	li	a5,23
8000836c:	fce7ffe3          	bgeu	a5,a4,8000834a <.L13>

80008370 <.LBB3>:
    for (uint8_t i = 0; i < PWM_SOC_OUTPUT_TO_PWM_MAX_COUNT; i++) {
80008370:	00010f23          	sb	zero,30(sp)
80008374:	a83d                	j	800083b2 <.L14>

80008376 <.L15>:
        pwm_x->PWM[i].CFG0 = 0;
80008376:	01e14783          	lbu	a5,30(sp)
8000837a:	4732                	lw	a4,12(sp)
8000837c:	07c1                	addi	a5,a5,16
8000837e:	0792                	slli	a5,a5,0x4
80008380:	97ba                	add	a5,a5,a4
80008382:	0007a023          	sw	zero,0(a5)
        pwm_x->PWM[i].CFG1 = PWMV2_PWM_CFG1_FORCE_TIME_SET(pwm_force_none);
80008386:	01e14783          	lbu	a5,30(sp)
8000838a:	4732                	lw	a4,12(sp)
8000838c:	07c1                	addi	a5,a5,16
8000838e:	0792                	slli	a5,a5,0x4
80008390:	97ba                	add	a5,a5,a4
80008392:	00030737          	lui	a4,0x30
80008396:	c3d8                	sw	a4,4(a5)
        pwm_x->PWM[i].DEAD_AREA = 0;
80008398:	01e14783          	lbu	a5,30(sp)
8000839c:	4732                	lw	a4,12(sp)
8000839e:	07c1                	addi	a5,a5,16
800083a0:	0792                	slli	a5,a5,0x4
800083a2:	97ba                	add	a5,a5,a4
800083a4:	0007a423          	sw	zero,8(a5)
    for (uint8_t i = 0; i < PWM_SOC_OUTPUT_TO_PWM_MAX_COUNT; i++) {
800083a8:	01e14783          	lbu	a5,30(sp)
800083ac:	0785                	addi	a5,a5,1
800083ae:	00f10f23          	sb	a5,30(sp)

800083b2 <.L14>:
800083b2:	01e14703          	lbu	a4,30(sp)
800083b6:	479d                	li	a5,7
800083b8:	fae7ffe3          	bgeu	a5,a4,80008376 <.L15>

800083bc <.LBB4>:
    for (uint8_t i = 0; i < PWM_SOC_CALCULATE_MAX_COUNT; i++) {
800083bc:	00010ea3          	sb	zero,29(sp)
800083c0:	a805                	j	800083f0 <.L16>

800083c2 <.L17>:
        pwm_x->CAL[i].CFG0 = 0;
800083c2:	01d14783          	lbu	a5,29(sp)
800083c6:	4732                	lw	a4,12(sp)
800083c8:	06078793          	addi	a5,a5,96
800083cc:	0792                	slli	a5,a5,0x4
800083ce:	97ba                	add	a5,a5,a4
800083d0:	0007a023          	sw	zero,0(a5)
        pwm_x->CAL[i].CFG1 = 0;
800083d4:	01d14783          	lbu	a5,29(sp)
800083d8:	4732                	lw	a4,12(sp)
800083da:	06078793          	addi	a5,a5,96
800083de:	0792                	slli	a5,a5,0x4
800083e0:	97ba                	add	a5,a5,a4
800083e2:	0007a223          	sw	zero,4(a5)
    for (uint8_t i = 0; i < PWM_SOC_CALCULATE_MAX_COUNT; i++) {
800083e6:	01d14783          	lbu	a5,29(sp)
800083ea:	0785                	addi	a5,a5,1
800083ec:	00f10ea3          	sb	a5,29(sp)

800083f0 <.L16>:
800083f0:	01d14703          	lbu	a4,29(sp)
800083f4:	47bd                	li	a5,15
800083f6:	fce7f6e3          	bgeu	a5,a4,800083c2 <.L17>

800083fa <.LBE4>:
}
800083fa:	0001                	nop
800083fc:	0001                	nop
800083fe:	6105                	addi	sp,sp,32
80008400:	8082                	ret

Disassembly of section .text.pwmv2_config_cmp:

80008402 <pwmv2_config_cmp>:
{
80008402:	1101                	addi	sp,sp,-32
80008404:	ce06                	sw	ra,28(sp)
80008406:	c62a                	sw	a0,12(sp)
80008408:	87ae                	mv	a5,a1
8000840a:	c232                	sw	a2,4(sp)
8000840c:	00f105a3          	sb	a5,11(sp)
    pwmv2_select_cmp_source(pwm_x, index, config->cmp_source, config->cmp_source_index);
80008410:	4792                	lw	a5,4(sp)
80008412:	0067c703          	lbu	a4,6(a5)
80008416:	4792                	lw	a5,4(sp)
80008418:	0087c683          	lbu	a3,8(a5)
8000841c:	00b14783          	lbu	a5,11(sp)
80008420:	863a                	mv	a2,a4
80008422:	85be                	mv	a1,a5
80008424:	4532                	lw	a0,12(sp)
80008426:	e7dfc0ef          	jal	800052a2 <pwmv2_select_cmp_source>
    pwmv2_cmp_update_trig_time(pwm_x, index, config->update_trigger);
8000842a:	4792                	lw	a5,4(sp)
8000842c:	00a7c703          	lbu	a4,10(a5)
80008430:	00b14783          	lbu	a5,11(sp)
80008434:	863a                	mv	a2,a4
80008436:	85be                	mv	a1,a5
80008438:	4532                	lw	a0,12(sp)
8000843a:	e17fc0ef          	jal	80005250 <pwmv2_cmp_update_trig_time>
    if (config->update_trigger == pwm_shadow_register_update_on_trigmux) {
8000843e:	4792                	lw	a5,4(sp)
80008440:	00a7c703          	lbu	a4,10(a5)
80008444:	478d                	li	a5,3
80008446:	00f71c63          	bne	a4,a5,8000845e <.L19>
        pwmv2_select_cmp_trigmux(pwm_x, index, config->update_trigger_index);
8000844a:	4792                	lw	a5,4(sp)
8000844c:	00b7c703          	lbu	a4,11(a5)
80008450:	00b14783          	lbu	a5,11(sp)
80008454:	863a                	mv	a2,a4
80008456:	85be                	mv	a1,a5
80008458:	4532                	lw	a0,12(sp)
8000845a:	da5fc0ef          	jal	800051fe <pwmv2_select_cmp_trigmux>

8000845e <.L19>:
    if (index >= PWM_CMP_UNABLE_OUTPUT_INDEX) {
8000845e:	00b14703          	lbu	a4,11(sp)
80008462:	47bd                	li	a5,15
80008464:	00e7fc63          	bgeu	a5,a4,8000847c <.L20>
        pwmv2_cmp_select_counter(pwm_x, index, config->cmp_source_index);
80008468:	4792                	lw	a5,4(sp)
8000846a:	0087c703          	lbu	a4,8(a5)
8000846e:	00b14783          	lbu	a5,11(sp)
80008472:	863a                	mv	a2,a4
80008474:	85be                	mv	a1,a5
80008476:	4532                	lw	a0,12(sp)
80008478:	e89fc0ef          	jal	80005300 <pwmv2_cmp_select_counter>

8000847c <.L20>:
    if (config->cmp_source == cmp_value_from_shadow_val) {
8000847c:	4792                	lw	a5,4(sp)
8000847e:	0067c783          	lbu	a5,6(a5)
80008482:	e7a9                	bnez	a5,800084cc <.L24>
        pwmv2_shadow_register_unlock(pwm_x);
80008484:	4532                	lw	a0,12(sp)
80008486:	d63fc0ef          	jal	800051e8 <pwmv2_shadow_register_unlock>
        if (config->enable_hrcmp) {
8000848a:	4792                	lw	a5,4(sp)
8000848c:	0057c783          	lbu	a5,5(a5)
80008490:	c385                	beqz	a5,800084b0 <.L22>
            pwmv2_set_shadow_val(pwm_x, config->cmp_source_index, config->cmp, config->hrcmp, config->enable_half_cmp);
80008492:	4792                	lw	a5,4(sp)
80008494:	0087c583          	lbu	a1,8(a5)
80008498:	4792                	lw	a5,4(sp)
8000849a:	4390                	lw	a2,0(a5)
8000849c:	4792                	lw	a5,4(sp)
8000849e:	00c7c683          	lbu	a3,12(a5)
800084a2:	4792                	lw	a5,4(sp)
800084a4:	0047c783          	lbu	a5,4(a5)
800084a8:	873e                	mv	a4,a5
800084aa:	4532                	lw	a0,12(sp)
800084ac:	339d                	jal	80008212 <pwmv2_set_shadow_val>
800084ae:	a829                	j	800084c8 <.L23>

800084b0 <.L22>:
            pwmv2_set_shadow_val(pwm_x, config->cmp_source_index, config->cmp, 0, config->enable_half_cmp);
800084b0:	4792                	lw	a5,4(sp)
800084b2:	0087c583          	lbu	a1,8(a5)
800084b6:	4792                	lw	a5,4(sp)
800084b8:	4390                	lw	a2,0(a5)
800084ba:	4792                	lw	a5,4(sp)
800084bc:	0047c783          	lbu	a5,4(a5)
800084c0:	873e                	mv	a4,a5
800084c2:	4681                	li	a3,0
800084c4:	4532                	lw	a0,12(sp)
800084c6:	33b1                	jal	80008212 <pwmv2_set_shadow_val>

800084c8 <.L23>:
        pwmv2_shadow_register_lock(pwm_x);
800084c8:	4532                	lw	a0,12(sp)
800084ca:	3b05                	jal	800081fa <pwmv2_shadow_register_lock>

800084cc <.L24>:
}
800084cc:	0001                	nop
800084ce:	40f2                	lw	ra,28(sp)
800084d0:	6105                	addi	sp,sp,32
800084d2:	8082                	ret

Disassembly of section .text.pwmv2_setup_waveform_in_pair:

800084d4 <pwmv2_setup_waveform_in_pair>:
}

hpm_stat_t pwmv2_setup_waveform_in_pair(PWMV2_Type *pwm_x, pwm_channel_t chn,
                        pwmv2_pair_config_t *pwm_pair_config, uint8_t cmp_start_index,
                        pwmv2_cmp_config_t *cmp, uint8_t cmp_num)
{
800084d4:	7179                	addi	sp,sp,-48
800084d6:	d606                	sw	ra,44(sp)
800084d8:	c62a                	sw	a0,12(sp)
800084da:	c232                	sw	a2,4(sp)
800084dc:	c03a                	sw	a4,0(sp)
800084de:	873e                	mv	a4,a5
800084e0:	87ae                	mv	a5,a1
800084e2:	00f105a3          	sb	a5,11(sp)
800084e6:	87b6                	mv	a5,a3
800084e8:	00f10523          	sb	a5,10(sp)
800084ec:	87ba                	mv	a5,a4
800084ee:	00f104a3          	sb	a5,9(sp)
    uint8_t i;

    for (i =  0; i < cmp_num; i++) {
800084f2:	00010fa3          	sb	zero,31(sp)
800084f6:	a03d                	j	80008524 <.L34>

800084f8 <.L35>:
        pwmv2_config_cmp(pwm_x, cmp_start_index + i, &cmp[i]);
800084f8:	00a14783          	lbu	a5,10(sp)
800084fc:	873e                	mv	a4,a5
800084fe:	01f14783          	lbu	a5,31(sp)
80008502:	97ba                	add	a5,a5,a4
80008504:	0ff7f693          	zext.b	a3,a5
80008508:	01f14783          	lbu	a5,31(sp)
8000850c:	0792                	slli	a5,a5,0x4
8000850e:	4702                	lw	a4,0(sp)
80008510:	97ba                	add	a5,a5,a4
80008512:	863e                	mv	a2,a5
80008514:	85b6                	mv	a1,a3
80008516:	4532                	lw	a0,12(sp)
80008518:	35ed                	jal	80008402 <pwmv2_config_cmp>
    for (i =  0; i < cmp_num; i++) {
8000851a:	01f14783          	lbu	a5,31(sp)
8000851e:	0785                	addi	a5,a5,1
80008520:	00f10fa3          	sb	a5,31(sp)

80008524 <.L34>:
80008524:	01f14703          	lbu	a4,31(sp)
80008528:	00914783          	lbu	a5,9(sp)
8000852c:	fcf766e3          	bltu	a4,a5,800084f8 <.L35>
    }
    pwmv2_config_pwm(pwm_x, chn, &pwm_pair_config->pwm[0], true);
80008530:	4712                	lw	a4,4(sp)
80008532:	00b14783          	lbu	a5,11(sp)
80008536:	4685                	li	a3,1
80008538:	863a                	mv	a2,a4
8000853a:	85be                	mv	a1,a5
8000853c:	4532                	lw	a0,12(sp)
8000853e:	e73fc0ef          	jal	800053b0 <pwmv2_config_pwm>
    pwmv2_config_pwm(pwm_x, chn + 1, &pwm_pair_config->pwm[1], true);
80008542:	00b14783          	lbu	a5,11(sp)
80008546:	0785                	addi	a5,a5,1
80008548:	0ff7f713          	zext.b	a4,a5
8000854c:	4792                	lw	a5,4(sp)
8000854e:	07f1                	addi	a5,a5,28
80008550:	4685                	li	a3,1
80008552:	863e                	mv	a2,a5
80008554:	85ba                	mv	a1,a4
80008556:	4532                	lw	a0,12(sp)
80008558:	e59fc0ef          	jal	800053b0 <pwmv2_config_pwm>

    return status_success;
8000855c:	4781                	li	a5,0
}
8000855e:	853e                	mv	a0,a5
80008560:	50b2                	lw	ra,44(sp)
80008562:	6145                	addi	sp,sp,48
80008564:	8082                	ret

Disassembly of section .text.pllctlv2_get_pll_freq_in_hz:

80008566 <pllctlv2_get_pll_freq_in_hz>:
        }
    }
}

uint32_t pllctlv2_get_pll_freq_in_hz(PLLCTLV2_Type *ptr, pllctlv2_pll_t pll)
{
80008566:	7139                	addi	sp,sp,-64
80008568:	de06                	sw	ra,60(sp)
8000856a:	c62a                	sw	a0,12(sp)
8000856c:	87ae                	mv	a5,a1
8000856e:	00f105a3          	sb	a5,11(sp)
    uint32_t freq = 0;
80008572:	d602                	sw	zero,44(sp)
    if ((ptr != NULL) && (pll < PLLCTL_SOC_PLL_MAX_COUNT)) {
80008574:	47b2                	lw	a5,12(sp)
80008576:	12078963          	beqz	a5,800086a8 <.L34>
8000857a:	00b14703          	lbu	a4,11(sp)
8000857e:	4789                	li	a5,2
80008580:	12e7e463          	bltu	a5,a4,800086a8 <.L34>

80008584 <.LBB3>:
        uint32_t mfi = PLLCTLV2_PLL_MFI_MFI_GET(ptr->PLL[pll].MFI);
80008584:	00b14783          	lbu	a5,11(sp)
80008588:	4732                	lw	a4,12(sp)
8000858a:	0785                	addi	a5,a5,1
8000858c:	079e                	slli	a5,a5,0x7
8000858e:	97ba                	add	a5,a5,a4
80008590:	439c                	lw	a5,0(a5)
80008592:	07f7f793          	andi	a5,a5,127
80008596:	d23e                	sw	a5,36(sp)
        uint32_t mfn = PLLCTLV2_PLL_MFN_MFN_GET(ptr->PLL[pll].MFN);
80008598:	00b14783          	lbu	a5,11(sp)
8000859c:	4732                	lw	a4,12(sp)
8000859e:	0785                	addi	a5,a5,1
800085a0:	079e                	slli	a5,a5,0x7
800085a2:	97ba                	add	a5,a5,a4
800085a4:	43d8                	lw	a4,4(a5)
800085a6:	400007b7          	lui	a5,0x40000
800085aa:	17fd                	addi	a5,a5,-1 # 3fffffff <_extram_size+0x3dffffff>
800085ac:	8ff9                	and	a5,a5,a4
800085ae:	d03e                	sw	a5,32(sp)
        uint32_t mfd = PLLCTLV2_PLL_MFD_MFD_GET(ptr->PLL[pll].MFD);
800085b0:	00b14783          	lbu	a5,11(sp)
800085b4:	4732                	lw	a4,12(sp)
800085b6:	0785                	addi	a5,a5,1
800085b8:	079e                	slli	a5,a5,0x7
800085ba:	97ba                	add	a5,a5,a4
800085bc:	4798                	lw	a4,8(a5)
800085be:	400007b7          	lui	a5,0x40000
800085c2:	17fd                	addi	a5,a5,-1 # 3fffffff <_extram_size+0x3dffffff>
800085c4:	8ff9                	and	a5,a5,a4
800085c6:	ce3e                	sw	a5,28(sp)
        /* Trade-off for avoiding the float computing.
         * Ensure both `mfd` and `PLLCTLV2_PLL_XTAL_FREQ` are n * `FREQ_1MHz`, n is a positive integer
         */
        assert((mfd / FREQ_1MHz) * FREQ_1MHz == mfd);
800085c8:	4772                	lw	a4,28(sp)
800085ca:	431be7b7          	lui	a5,0x431be
800085ce:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
800085d2:	02f737b3          	mulhu	a5,a4,a5
800085d6:	83c9                	srli	a5,a5,0x12
800085d8:	000f46b7          	lui	a3,0xf4
800085dc:	24068693          	addi	a3,a3,576 # f4240 <__AXI_SRAM_segment_size__+0x74240>
800085e0:	02d787b3          	mul	a5,a5,a3
800085e4:	40f707b3          	sub	a5,a4,a5
800085e8:	cb89                	beqz	a5,800085fa <.L35>
800085ea:	06f00613          	li	a2,111
800085ee:	10c18593          	addi	a1,gp,268 # 800039a4 <.LC0>
800085f2:	14c18513          	addi	a0,gp,332 # 800039e4 <.LC1>
800085f6:	b18fd0ef          	jal	8000590e <__SEGGER_RTL_X_assert>

800085fa <.L35>:
        assert((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * FREQ_1MHz == PLLCTLV2_PLL_XTAL_FREQ);

        uint32_t scaled_num;
        uint32_t scaled_denom;
        uint32_t shifted_mfn;
        uint32_t max_mfn = 0xFFFFFFFF / (PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz);
800085fa:	0aaab7b7          	lui	a5,0xaaab
800085fe:	aaa78793          	addi	a5,a5,-1366 # aaaaaaa <_extram_size+0x8aaaaaa>
80008602:	cc3e                	sw	a5,24(sp)
        if (mfn < max_mfn) {
80008604:	5702                	lw	a4,32(sp)
80008606:	47e2                	lw	a5,24(sp)
80008608:	02f77f63          	bgeu	a4,a5,80008646 <.L36>
            scaled_num =  (PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * mfn;
8000860c:	5702                	lw	a4,32(sp)
8000860e:	87ba                	mv	a5,a4
80008610:	0786                	slli	a5,a5,0x1
80008612:	97ba                	add	a5,a5,a4
80008614:	078e                	slli	a5,a5,0x3
80008616:	c83e                	sw	a5,16(sp)
            scaled_denom = mfd / FREQ_1MHz;
80008618:	4772                	lw	a4,28(sp)
8000861a:	431be7b7          	lui	a5,0x431be
8000861e:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
80008622:	02f737b3          	mulhu	a5,a4,a5
80008626:	83c9                	srli	a5,a5,0x12
80008628:	ca3e                	sw	a5,20(sp)
            freq = PLLCTLV2_PLL_XTAL_FREQ * mfi + scaled_num / scaled_denom;
8000862a:	5712                	lw	a4,36(sp)
8000862c:	016e37b7          	lui	a5,0x16e3
80008630:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80008634:	02f70733          	mul	a4,a4,a5
80008638:	46c2                	lw	a3,16(sp)
8000863a:	47d2                	lw	a5,20(sp)
8000863c:	02f6d7b3          	divu	a5,a3,a5
80008640:	97ba                	add	a5,a5,a4
80008642:	d63e                	sw	a5,44(sp)
80008644:	a095                	j	800086a8 <.L34>

80008646 <.L36>:
        } else {
            shifted_mfn = mfn;
80008646:	5782                	lw	a5,32(sp)
80008648:	d43e                	sw	a5,40(sp)
            while (shifted_mfn > max_mfn) {
8000864a:	a021                	j	80008652 <.L37>

8000864c <.L38>:
                shifted_mfn >>= 1;
8000864c:	57a2                	lw	a5,40(sp)
8000864e:	8385                	srli	a5,a5,0x1
80008650:	d43e                	sw	a5,40(sp)

80008652 <.L37>:
            while (shifted_mfn > max_mfn) {
80008652:	5722                	lw	a4,40(sp)
80008654:	47e2                	lw	a5,24(sp)
80008656:	fee7ebe3          	bltu	a5,a4,8000864c <.L38>
            }
            scaled_denom = mfd / FREQ_1MHz;
8000865a:	4772                	lw	a4,28(sp)
8000865c:	431be7b7          	lui	a5,0x431be
80008660:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
80008664:	02f737b3          	mulhu	a5,a4,a5
80008668:	83c9                	srli	a5,a5,0x12
8000866a:	ca3e                	sw	a5,20(sp)
            freq = PLLCTLV2_PLL_XTAL_FREQ * mfi + ((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * shifted_mfn) / scaled_denom +  ((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * (mfn - shifted_mfn)) / scaled_denom;
8000866c:	5712                	lw	a4,36(sp)
8000866e:	016e37b7          	lui	a5,0x16e3
80008672:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80008676:	02f706b3          	mul	a3,a4,a5
8000867a:	5722                	lw	a4,40(sp)
8000867c:	87ba                	mv	a5,a4
8000867e:	0786                	slli	a5,a5,0x1
80008680:	97ba                	add	a5,a5,a4
80008682:	078e                	slli	a5,a5,0x3
80008684:	873e                	mv	a4,a5
80008686:	47d2                	lw	a5,20(sp)
80008688:	02f757b3          	divu	a5,a4,a5
8000868c:	96be                	add	a3,a3,a5
8000868e:	5702                	lw	a4,32(sp)
80008690:	57a2                	lw	a5,40(sp)
80008692:	8f1d                	sub	a4,a4,a5
80008694:	87ba                	mv	a5,a4
80008696:	0786                	slli	a5,a5,0x1
80008698:	97ba                	add	a5,a5,a4
8000869a:	078e                	slli	a5,a5,0x3
8000869c:	873e                	mv	a4,a5
8000869e:	47d2                	lw	a5,20(sp)
800086a0:	02f757b3          	divu	a5,a4,a5
800086a4:	97b6                	add	a5,a5,a3
800086a6:	d63e                	sw	a5,44(sp)

800086a8 <.L34>:
        }
    }
    return freq;
800086a8:	57b2                	lw	a5,44(sp)
}
800086aa:	853e                	mv	a0,a5
800086ac:	50f2                	lw	ra,60(sp)
800086ae:	6121                	addi	sp,sp,64
800086b0:	8082                	ret

Disassembly of section .text.pllctlv2_get_pll_postdiv_freq_in_hz:

800086b2 <pllctlv2_get_pll_postdiv_freq_in_hz>:

uint32_t pllctlv2_get_pll_postdiv_freq_in_hz(PLLCTLV2_Type *ptr, pllctlv2_pll_t pll, pllctlv2_clk_t clk)
{
800086b2:	7179                	addi	sp,sp,-48
800086b4:	d606                	sw	ra,44(sp)
800086b6:	c62a                	sw	a0,12(sp)
800086b8:	87ae                	mv	a5,a1
800086ba:	8732                	mv	a4,a2
800086bc:	00f105a3          	sb	a5,11(sp)
800086c0:	87ba                	mv	a5,a4
800086c2:	00f10523          	sb	a5,10(sp)
    uint32_t postdiv_freq = 0;
800086c6:	ce02                	sw	zero,28(sp)
    if ((ptr != NULL) && (pll < PLLCTL_SOC_PLL_MAX_COUNT)) {
800086c8:	47b2                	lw	a5,12(sp)
800086ca:	cba5                	beqz	a5,8000873a <.L41>
800086cc:	00b14703          	lbu	a4,11(sp)
800086d0:	4789                	li	a5,2
800086d2:	06e7e463          	bltu	a5,a4,8000873a <.L41>

800086d6 <.LBB4>:
        uint32_t postdiv = PLLCTLV2_PLL_DIV_DIV_GET(ptr->PLL[pll].DIV[clk]);
800086d6:	00b14683          	lbu	a3,11(sp)
800086da:	00a14783          	lbu	a5,10(sp)
800086de:	4732                	lw	a4,12(sp)
800086e0:	0696                	slli	a3,a3,0x5
800086e2:	97b6                	add	a5,a5,a3
800086e4:	03078793          	addi	a5,a5,48
800086e8:	078a                	slli	a5,a5,0x2
800086ea:	97ba                	add	a5,a5,a4
800086ec:	439c                	lw	a5,0(a5)
800086ee:	03f7f793          	andi	a5,a5,63
800086f2:	cc3e                	sw	a5,24(sp)
        uint32_t pll_freq = pllctlv2_get_pll_freq_in_hz(ptr, pll);
800086f4:	00b14783          	lbu	a5,11(sp)
800086f8:	85be                	mv	a1,a5
800086fa:	4532                	lw	a0,12(sp)
800086fc:	35ad                	jal	80008566 <pllctlv2_get_pll_freq_in_hz>
800086fe:	ca2a                	sw	a0,20(sp)
        postdiv_freq = (uint32_t) (pll_freq / (100 + postdiv * 100 / 5U) * 100);
80008700:	4762                	lw	a4,24(sp)
80008702:	87ba                	mv	a5,a4
80008704:	078a                	slli	a5,a5,0x2
80008706:	97ba                	add	a5,a5,a4
80008708:	00279713          	slli	a4,a5,0x2
8000870c:	97ba                	add	a5,a5,a4
8000870e:	078a                	slli	a5,a5,0x2
80008710:	873e                	mv	a4,a5
80008712:	ccccd7b7          	lui	a5,0xccccd
80008716:	ccd78793          	addi	a5,a5,-819 # cccccccd <__FLASH_segment_end__+0x4bcccccd>
8000871a:	02f737b3          	mulhu	a5,a4,a5
8000871e:	8389                	srli	a5,a5,0x2
80008720:	06478793          	addi	a5,a5,100
80008724:	4752                	lw	a4,20(sp)
80008726:	02f75733          	divu	a4,a4,a5
8000872a:	87ba                	mv	a5,a4
8000872c:	078a                	slli	a5,a5,0x2
8000872e:	97ba                	add	a5,a5,a4
80008730:	00279713          	slli	a4,a5,0x2
80008734:	97ba                	add	a5,a5,a4
80008736:	078a                	slli	a5,a5,0x2
80008738:	ce3e                	sw	a5,28(sp)

8000873a <.L41>:
    }

    return postdiv_freq;
8000873a:	47f2                	lw	a5,28(sp)
}
8000873c:	853e                	mv	a0,a5
8000873e:	50b2                	lw	ra,44(sp)
80008740:	6145                	addi	sp,sp,48
80008742:	8082                	ret

Disassembly of section .text.adc16_get_channel_default_config:

80008744 <adc16_get_channel_default_config>:

void adc16_get_channel_default_config(adc16_channel_config_t *config)
{
80008744:	1141                	addi	sp,sp,-16
80008746:	c62a                	sw	a0,12(sp)
    config->ch                 = 0;
80008748:	47b2                	lw	a5,12(sp)
8000874a:	00078023          	sb	zero,0(a5)
    config->sample_cycle       = 10;
8000874e:	47b2                	lw	a5,12(sp)
80008750:	4729                	li	a4,10
80008752:	c798                	sw	a4,8(a5)
    config->sample_cycle_shift = 0;
80008754:	47b2                	lw	a5,12(sp)
80008756:	000783a3          	sb	zero,7(a5)
    config->thshdh             = 0xffff;
8000875a:	47b2                	lw	a5,12(sp)
8000875c:	577d                	li	a4,-1
8000875e:	00e79123          	sh	a4,2(a5)
    config->thshdl             = 0x0000;
80008762:	47b2                	lw	a5,12(sp)
80008764:	00079223          	sh	zero,4(a5)
    config->wdog_int_en        = false;
80008768:	47b2                	lw	a5,12(sp)
8000876a:	00078323          	sb	zero,6(a5)
}
8000876e:	0001                	nop
80008770:	0141                	addi	sp,sp,16
80008772:	8082                	ret

Disassembly of section .text.adc16_do_calibration:

80008774 <adc16_do_calibration>:

static hpm_stat_t adc16_do_calibration(ADC16_Type *ptr)
{
80008774:	7155                	addi	sp,sp,-208
80008776:	c786                	sw	ra,204(sp)
80008778:	c62a                	sw	a0,12(sp)
    uint64_t param64;
    uint32_t param32;
    uint32_t temp;

    /* Get input clock divider */
    clk_div_temp = ADC16_CONV_CFG1_CLOCK_DIVIDER_GET(ptr->CONV_CFG1);
8000877a:	4532                	lw	a0,12(sp)
8000877c:	6585                	lui	a1,0x1
8000877e:	95aa                	add	a1,a1,a0
80008780:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008784:	89bd                	andi	a1,a1,15
80008786:	db2e                	sw	a1,180(sp)

    /* Set input clock divider temporarily */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008788:	4532                	lw	a0,12(sp)
8000878a:	6585                	lui	a1,0x1
8000878c:	95aa                	add	a1,a1,a0
8000878e:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008792:	99c1                	andi	a1,a1,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
80008794:	0015e513          	ori	a0,a1,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008798:	4332                	lw	t1,12(sp)
8000879a:	6585                	lui	a1,0x1
8000879c:	959a                	add	a1,a1,t1
8000879e:	10a5a223          	sw	a0,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
800087a2:	4532                	lw	a0,12(sp)
800087a4:	6585                	lui	a1,0x1
800087a6:	95aa                	add	a1,a1,a0
800087a8:	2005a503          	lw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
800087ac:	6585                	lui	a1,0x1
800087ae:	8d4d                	or	a0,a0,a1
800087b0:	4332                	lw	t1,12(sp)
800087b2:	6585                	lui	a1,0x1
800087b4:	959a                	add	a1,a1,t1
800087b6:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
800087ba:	df02                	sw	zero,188(sp)
800087bc:	a811                	j	800087d0 <.L4>

800087be <.L5>:
        adc16_params[i] = 0;
800087be:	557a                	lw	a0,188(sp)
800087c0:	080c                	addi	a1,sp,16
800087c2:	050a                	slli	a0,a0,0x2
800087c4:	95aa                	add	a1,a1,a0
800087c6:	0005a023          	sw	zero,0(a1)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
800087ca:	55fa                	lw	a1,188(sp)
800087cc:	0585                	addi	a1,a1,1
800087ce:	df2e                	sw	a1,188(sp)

800087d0 <.L4>:
800087d0:	557a                	lw	a0,188(sp)
800087d2:	02100593          	li	a1,33
800087d6:	fea5f4e3          	bgeu	a1,a0,800087be <.L5>
    }

    /* Enable reg_en */
    /* Enable bandgap_en */
    ptr->ADC16_CONFIG0 |= ADC16_ADC16_CONFIG0_REG_EN_MASK
800087da:	4532                	lw	a0,12(sp)
800087dc:	6585                	lui	a1,0x1
800087de:	95aa                	add	a1,a1,a0
800087e0:	4445a503          	lw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
800087e4:	018005b7          	lui	a1,0x1800
800087e8:	8d4d                	or	a0,a0,a1
800087ea:	4332                	lw	t1,12(sp)
800087ec:	6585                	lui	a1,0x1
800087ee:	959a                	add	a1,a1,t1
800087f0:	44a5a223          	sw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
                       |  ADC16_ADC16_CONFIG0_BANDGAP_EN_MASK;

    /* Set cal_avg_cfg for 32 loops */
    ptr->ADC16_CONFIG0 = (ptr->ADC16_CONFIG0 & ~ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK)
800087f4:	4532                	lw	a0,12(sp)
800087f6:	6585                	lui	a1,0x1
800087f8:	95aa                	add	a1,a1,a0
800087fa:	4445a503          	lw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
800087fe:	ff9005b7          	lui	a1,0xff900
80008802:	15fd                	addi	a1,a1,-1 # ff8fffff <__AHB_SRAM_segment_end__+0xf6f7fff>
80008804:	8d6d                	and	a0,a0,a1
                       | ADC16_ADC16_CONFIG0_CAL_AVG_CFG_SET(5);
80008806:	005005b7          	lui	a1,0x500
8000880a:	8d4d                	or	a0,a0,a1
    ptr->ADC16_CONFIG0 = (ptr->ADC16_CONFIG0 & ~ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK)
8000880c:	4332                	lw	t1,12(sp)
8000880e:	6585                	lui	a1,0x1
80008810:	959a                	add	a1,a1,t1
80008812:	44a5a223          	sw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>

    /* Enable ahb_en */
    ptr->ADC_CFG0 |= ADC16_ADC_CFG0_ADC_AHB_EN_MASK | (1 << 2);
80008816:	4532                	lw	a0,12(sp)
80008818:	6585                	lui	a1,0x1
8000881a:	95aa                	add	a1,a1,a0
8000881c:	1085a503          	lw	a0,264(a1) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>
80008820:	200005b7          	lui	a1,0x20000
80008824:	0591                	addi	a1,a1,4 # 20000004 <_extram_size+0x1e000004>
80008826:	8d4d                	or	a0,a0,a1
80008828:	4332                	lw	t1,12(sp)
8000882a:	6585                	lui	a1,0x1
8000882c:	959a                	add	a1,a1,t1
8000882e:	10a5a423          	sw	a0,264(a1) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008832:	4532                	lw	a0,12(sp)
80008834:	6585                	lui	a1,0x1
80008836:	95aa                	add	a1,a1,a0
80008838:	2005a503          	lw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
8000883c:	75fd                	lui	a1,0xfffff
8000883e:	15fd                	addi	a1,a1,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
80008840:	8d6d                	and	a0,a0,a1
80008842:	4332                	lw	t1,12(sp)
80008844:	6585                	lui	a1,0x1
80008846:	959a                	add	a1,a1,t1
80008848:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
8000884c:	4532                	lw	a0,12(sp)
8000884e:	6585                	lui	a1,0x1
80008850:	95aa                	add	a1,a1,a0
80008852:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008856:	ff05f513          	andi	a0,a1,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
8000885a:	55da                	lw	a1,180(sp)
8000885c:	89bd                	andi	a1,a1,15
8000885e:	8d4d                	or	a0,a0,a1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008860:	4332                	lw	t1,12(sp)
80008862:	6585                	lui	a1,0x1
80008864:	959a                	add	a1,a1,t1
80008866:	10a5a223          	sw	a0,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    for (j = 0; j < 4; j++) {
8000886a:	dd02                	sw	zero,184(sp)
8000886c:	a841                	j	800088fc <.L6>

8000886e <.L10>:
        /* Set startcal */
        ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_STARTCAL_MASK;
8000886e:	4532                	lw	a0,12(sp)
80008870:	6585                	lui	a1,0x1
80008872:	95aa                	add	a1,a1,a0
80008874:	2005a583          	lw	a1,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008878:	0045e513          	ori	a0,a1,4
8000887c:	4332                	lw	t1,12(sp)
8000887e:	6585                	lui	a1,0x1
80008880:	959a                	add	a1,a1,t1
80008882:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

        /* Clear startcal */
        ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_STARTCAL_MASK;
80008886:	4532                	lw	a0,12(sp)
80008888:	6585                	lui	a1,0x1
8000888a:	95aa                	add	a1,a1,a0
8000888c:	2005a583          	lw	a1,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008890:	ffb5f513          	andi	a0,a1,-5
80008894:	4332                	lw	t1,12(sp)
80008896:	6585                	lui	a1,0x1
80008898:	959a                	add	a1,a1,t1
8000889a:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

        /* Polling calibration status */
        while (ADC16_ANA_STATUS_CALON_GET(ptr->ANA_STATUS)) {
8000889e:	0001                	nop

800088a0 <.L7>:
800088a0:	4532                	lw	a0,12(sp)
800088a2:	6585                	lui	a1,0x1
800088a4:	95aa                	add	a1,a1,a0
800088a6:	2105a583          	lw	a1,528(a1) # 1210 <__NOR_CFG_OPTION_segment_size__+0x610>
800088aa:	0805f593          	andi	a1,a1,128
800088ae:	f9ed                	bnez	a1,800088a0 <.L7>
        }

        /* Read parameters */
        for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
800088b0:	df02                	sw	zero,188(sp)
800088b2:	a82d                	j	800088ec <.L8>

800088b4 <.L9>:
            adc16_params[i] += ADC16_ADC16_PARAMS_PARAM_VAL_GET(ptr->ADC16_PARAMS[i]);
800088b4:	4532                	lw	a0,12(sp)
800088b6:	537a                	lw	t1,188(sp)
800088b8:	6585                	lui	a1,0x1
800088ba:	a0058593          	addi	a1,a1,-1536 # a00 <__ILM_segment_used_end__+0x472>
800088be:	959a                	add	a1,a1,t1
800088c0:	0586                	slli	a1,a1,0x1
800088c2:	95aa                	add	a1,a1,a0
800088c4:	0005d583          	lhu	a1,0(a1)
800088c8:	0805c5b3          	zext.h	a1,a1
800088cc:	832e                	mv	t1,a1
800088ce:	557a                	lw	a0,188(sp)
800088d0:	080c                	addi	a1,sp,16
800088d2:	050a                	slli	a0,a0,0x2
800088d4:	95aa                	add	a1,a1,a0
800088d6:	418c                	lw	a1,0(a1)
800088d8:	00b30533          	add	a0,t1,a1
800088dc:	537a                	lw	t1,188(sp)
800088de:	080c                	addi	a1,sp,16
800088e0:	030a                	slli	t1,t1,0x2
800088e2:	959a                	add	a1,a1,t1
800088e4:	c188                	sw	a0,0(a1)
        for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
800088e6:	55fa                	lw	a1,188(sp)
800088e8:	0585                	addi	a1,a1,1
800088ea:	df2e                	sw	a1,188(sp)

800088ec <.L8>:
800088ec:	557a                	lw	a0,188(sp)
800088ee:	02100593          	li	a1,33
800088f2:	fca5f1e3          	bgeu	a1,a0,800088b4 <.L9>
    for (j = 0; j < 4; j++) {
800088f6:	55ea                	lw	a1,184(sp)
800088f8:	0585                	addi	a1,a1,1
800088fa:	dd2e                	sw	a1,184(sp)

800088fc <.L6>:
800088fc:	556a                	lw	a0,184(sp)
800088fe:	458d                	li	a1,3
80008900:	f6a5f7e3          	bgeu	a1,a0,8000886e <.L10>
        }
    }

    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] -= 0x800;
80008904:	45da                	lw	a1,148(sp)
80008906:	80058593          	addi	a1,a1,-2048
8000890a:	cb2e                	sw	a1,148(sp)
    param01 = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] - adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33];
8000890c:	454a                	lw	a0,144(sp)
8000890e:	45da                	lw	a1,148(sp)
80008910:	40b505b3          	sub	a1,a0,a1
80008914:	d92e                	sw	a1,176(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] -
80008916:	4542                	lw	a0,16(sp)
                                                    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33];
80008918:	45da                	lw	a1,148(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] -
8000891a:	40b505b3          	sub	a1,a0,a1
8000891e:	c92e                	sw	a1,144(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] = 0;
80008920:	c802                	sw	zero,16(sp)

    for (i = 1; i < ADC16_SOC_PARAMS_LEN - 2; i++) {
80008922:	4585                	li	a1,1
80008924:	df2e                	sw	a1,188(sp)
80008926:	a815                	j	8000895a <.L11>

80008928 <.L12>:
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
80008928:	454a                	lw	a0,144(sp)
8000892a:	537a                	lw	t1,188(sp)
8000892c:	080c                	addi	a1,sp,16
8000892e:	030a                	slli	t1,t1,0x2
80008930:	959a                	add	a1,a1,t1
80008932:	418c                	lw	a1,0(a1)
80008934:	952e                	add	a0,a0,a1
                          adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] + adc16_params[i - 1];
80008936:	45da                	lw	a1,148(sp)
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
80008938:	8d0d                	sub	a0,a0,a1
                          adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] + adc16_params[i - 1];
8000893a:	55fa                	lw	a1,188(sp)
8000893c:	fff58313          	addi	t1,a1,-1
80008940:	080c                	addi	a1,sp,16
80008942:	030a                	slli	t1,t1,0x2
80008944:	959a                	add	a1,a1,t1
80008946:	418c                	lw	a1,0(a1)
80008948:	952e                	add	a0,a0,a1
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
8000894a:	537a                	lw	t1,188(sp)
8000894c:	080c                	addi	a1,sp,16
8000894e:	030a                	slli	t1,t1,0x2
80008950:	959a                	add	a1,a1,t1
80008952:	c188                	sw	a0,0(a1)
    for (i = 1; i < ADC16_SOC_PARAMS_LEN - 2; i++) {
80008954:	55fa                	lw	a1,188(sp)
80008956:	0585                	addi	a1,a1,1
80008958:	df2e                	sw	a1,188(sp)

8000895a <.L11>:
8000895a:	557a                	lw	a0,188(sp)
8000895c:	45fd                	li	a1,31
8000895e:	fca5f5e3          	bgeu	a1,a0,80008928 <.L12>
    }

    param02 = (param01 + adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA31] + adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32]) >> 6;
80008962:	453a                	lw	a0,140(sp)
80008964:	55ca                	lw	a1,176(sp)
80008966:	952e                	add	a0,a0,a1
80008968:	45ca                	lw	a1,144(sp)
8000896a:	95aa                	add	a1,a1,a0
8000896c:	8199                	srli	a1,a1,0x6
8000896e:	d72e                	sw	a1,172(sp)
    param64 = 0x10000ll * param02;
80008970:	55ba                	lw	a1,172(sp)
80008972:	862e                	mv	a2,a1
80008974:	4681                	li	a3,0
80008976:	01065593          	srli	a1,a2,0x10
8000897a:	01069793          	slli	a5,a3,0x10
8000897e:	8fcd                	or	a5,a5,a1
80008980:	01061713          	slli	a4,a2,0x10
80008984:	d13a                	sw	a4,160(sp)
80008986:	d33e                	sw	a5,164(sp)
    param64 = param64 / (0x20000 - param02 / 2);
80008988:	57ba                	lw	a5,172(sp)
8000898a:	8385                	srli	a5,a5,0x1
8000898c:	00020737          	lui	a4,0x20
80008990:	40f707b3          	sub	a5,a4,a5
80008994:	883e                	mv	a6,a5
80008996:	4881                	li	a7,0
80008998:	8642                	mv	a2,a6
8000899a:	86c6                	mv	a3,a7
8000899c:	550a                	lw	a0,160(sp)
8000899e:	559a                	lw	a1,164(sp)
800089a0:	1cf000ef          	jal	8000936e <__udivdi3>
800089a4:	872a                	mv	a4,a0
800089a6:	87ae                	mv	a5,a1
800089a8:	d13a                	sw	a4,160(sp)
800089aa:	d33e                	sw	a5,164(sp)
    param32 = (uint32_t)param64;
800089ac:	578a                	lw	a5,160(sp)
800089ae:	cf3e                	sw	a5,156(sp)

    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
800089b0:	df02                	sw	zero,188(sp)
800089b2:	a005                	j	800089d2 <.L13>

800089b4 <.L14>:
        adc16_params[i] >>= 6;
800089b4:	577a                	lw	a4,188(sp)
800089b6:	081c                	addi	a5,sp,16
800089b8:	070a                	slli	a4,a4,0x2
800089ba:	97ba                	add	a5,a5,a4
800089bc:	439c                	lw	a5,0(a5)
800089be:	0067d713          	srli	a4,a5,0x6
800089c2:	56fa                	lw	a3,188(sp)
800089c4:	081c                	addi	a5,sp,16
800089c6:	068a                	slli	a3,a3,0x2
800089c8:	97b6                	add	a5,a5,a3
800089ca:	c398                	sw	a4,0(a5)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
800089cc:	57fa                	lw	a5,188(sp)
800089ce:	0785                	addi	a5,a5,1
800089d0:	df3e                	sw	a5,188(sp)

800089d2 <.L13>:
800089d2:	577a                	lw	a4,188(sp)
800089d4:	02100793          	li	a5,33
800089d8:	fce7fee3          	bgeu	a5,a4,800089b4 <.L14>
    }

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
800089dc:	4732                	lw	a4,12(sp)
800089de:	6785                	lui	a5,0x1
800089e0:	97ba                	add	a5,a5,a4
800089e2:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
800089e6:	6785                	lui	a5,0x1
800089e8:	8f5d                	or	a4,a4,a5
800089ea:	46b2                	lw	a3,12(sp)
800089ec:	6785                	lui	a5,0x1
800089ee:	97b6                	add	a5,a5,a3
800089f0:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
800089f4:	4732                	lw	a4,12(sp)
800089f6:	6785                	lui	a5,0x1
800089f8:	97ba                	add	a5,a5,a4
800089fa:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
800089fe:	9bc1                	andi	a5,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
80008a00:	0017e713          	ori	a4,a5,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008a04:	46b2                	lw	a3,12(sp)
80008a06:	6785                	lui	a5,0x1
80008a08:	97b6                	add	a5,a5,a3
80008a0a:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Write parameters */
    for (i = 0; i < ADC16_SOC_PARAMS_LEN ; i++) {
80008a0e:	df02                	sw	zero,188(sp)
80008a10:	a02d                	j	80008a3a <.L15>

80008a12 <.L16>:
        ptr->ADC16_PARAMS[i] = (uint16_t)(adc16_params[i]);
80008a12:	577a                	lw	a4,188(sp)
80008a14:	081c                	addi	a5,sp,16
80008a16:	070a                	slli	a4,a4,0x2
80008a18:	97ba                	add	a5,a5,a4
80008a1a:	439c                	lw	a5,0(a5)
80008a1c:	0807c733          	zext.h	a4,a5
80008a20:	46b2                	lw	a3,12(sp)
80008a22:	567a                	lw	a2,188(sp)
80008a24:	6785                	lui	a5,0x1
80008a26:	a0078793          	addi	a5,a5,-1536 # a00 <__ILM_segment_used_end__+0x472>
80008a2a:	97b2                	add	a5,a5,a2
80008a2c:	0786                	slli	a5,a5,0x1
80008a2e:	97b6                	add	a5,a5,a3
80008a30:	00e79023          	sh	a4,0(a5)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN ; i++) {
80008a34:	57fa                	lw	a5,188(sp)
80008a36:	0785                	addi	a5,a5,1
80008a38:	df3e                	sw	a5,188(sp)

80008a3a <.L15>:
80008a3a:	577a                	lw	a4,188(sp)
80008a3c:	02100793          	li	a5,33
80008a40:	fce7f9e3          	bgeu	a5,a4,80008a12 <.L16>
    }

    /* Set ADC16 Config0 */
    temp = ptr->ADC16_CONFIG0;
80008a44:	4732                	lw	a4,12(sp)
80008a46:	6785                	lui	a5,0x1
80008a48:	97ba                	add	a5,a5,a4
80008a4a:	4447a783          	lw	a5,1092(a5) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
80008a4e:	cd3e                	sw	a5,152(sp)

    temp &= ~(ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK | ADC16_ADC16_CONFIG0_CONV_PARAM_MASK);
80008a50:	476a                	lw	a4,152(sp)
80008a52:	ff8fc7b7          	lui	a5,0xff8fc
80008a56:	8ff9                	and	a5,a5,a4
80008a58:	cd3e                	sw	a5,152(sp)

    temp |= ADC16_ADC16_CONFIG0_REG_EN_MASK
         |  ADC16_ADC16_CONFIG0_BANDGAP_EN_MASK
         |  ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK
         |  ADC16_ADC16_CONFIG0_CONV_PARAM_SET(param32);
80008a5a:	477a                	lw	a4,156(sp)
80008a5c:	6791                	lui	a5,0x4
80008a5e:	17fd                	addi	a5,a5,-1 # 3fff <__BOOT_HEADER_segment_size__+0x1fff>
80008a60:	8f7d                	and	a4,a4,a5
    temp |= ADC16_ADC16_CONFIG0_REG_EN_MASK
80008a62:	47ea                	lw	a5,152(sp)
80008a64:	8f5d                	or	a4,a4,a5
80008a66:	01f007b7          	lui	a5,0x1f00
80008a6a:	8fd9                	or	a5,a5,a4
80008a6c:	cd3e                	sw	a5,152(sp)

    ptr->ADC16_CONFIG0 = temp;
80008a6e:	4732                	lw	a4,12(sp)
80008a70:	6785                	lui	a5,0x1
80008a72:	97ba                	add	a5,a5,a4
80008a74:	476a                	lw	a4,152(sp)
80008a76:	44e7a223          	sw	a4,1092(a5) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008a7a:	4732                	lw	a4,12(sp)
80008a7c:	6785                	lui	a5,0x1
80008a7e:	97ba                	add	a5,a5,a4
80008a80:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008a84:	ff07f713          	andi	a4,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
80008a88:	57da                	lw	a5,180(sp)
80008a8a:	8bbd                	andi	a5,a5,15
80008a8c:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008a8e:	46b2                	lw	a3,12(sp)
80008a90:	6785                	lui	a5,0x1
80008a92:	97b6                	add	a5,a5,a3
80008a94:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008a98:	4732                	lw	a4,12(sp)
80008a9a:	6785                	lui	a5,0x1
80008a9c:	97ba                	add	a5,a5,a4
80008a9e:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008aa2:	77fd                	lui	a5,0xfffff
80008aa4:	17fd                	addi	a5,a5,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
80008aa6:	8f7d                	and	a4,a4,a5
80008aa8:	46b2                	lw	a3,12(sp)
80008aaa:	6785                	lui	a5,0x1
80008aac:	97b6                	add	a5,a5,a3
80008aae:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    return status_success;
80008ab2:	4781                	li	a5,0
}
80008ab4:	853e                	mv	a0,a5
80008ab6:	40be                	lw	ra,204(sp)
80008ab8:	6169                	addi	sp,sp,208
80008aba:	8082                	ret

Disassembly of section .text.adc16_init:

80008abc <adc16_init>:

    return status_success;
}

hpm_stat_t adc16_init(ADC16_Type *ptr, adc16_config_t *config)
{
80008abc:	7179                	addi	sp,sp,-48
80008abe:	d606                	sw	ra,44(sp)
80008ac0:	c62a                	sw	a0,12(sp)
80008ac2:	c42e                	sw	a1,8(sp)
    uint32_t clk_div_temp;

    /* Set convert clock number and clock period */
    if (config->adc_clk_div - 1 > ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)  {
80008ac4:	47a2                	lw	a5,8(sp)
80008ac6:	43dc                	lw	a5,4(a5)
80008ac8:	fff78713          	addi	a4,a5,-1
80008acc:	47bd                	li	a5,15
80008ace:	00e7f463          	bgeu	a5,a4,80008ad6 <.L21>
        return status_invalid_argument;
80008ad2:	4789                	li	a5,2
80008ad4:	a21d                	j	80008bfa <.L22>

80008ad6 <.L21>:
    }

    /* Set ADC minimum conversion cycle and ADC clock divider */
    ptr->CONV_CFG1 = ADC16_CONV_CFG1_CONVERT_CLOCK_NUMBER_SET(config->res)
80008ad6:	47a2                	lw	a5,8(sp)
80008ad8:	0007c783          	lbu	a5,0(a5)
80008adc:	0792                	slli	a5,a5,0x4
80008ade:	1f07f713          	andi	a4,a5,496
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(config->adc_clk_div - 1);
80008ae2:	47a2                	lw	a5,8(sp)
80008ae4:	43dc                	lw	a5,4(a5)
80008ae6:	17fd                	addi	a5,a5,-1
80008ae8:	8bbd                	andi	a5,a5,15
80008aea:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = ADC16_CONV_CFG1_CONVERT_CLOCK_NUMBER_SET(config->res)
80008aec:	46b2                	lw	a3,12(sp)
80008aee:	6785                	lui	a5,0x1
80008af0:	97b6                	add	a5,a5,a3
80008af2:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Set ahb_en */
    /* Set the duration of the conversion */
    ptr->ADC_CFG0 = ADC16_ADC_CFG0_SEL_SYNC_AHB_SET(config->sel_sync_ahb)
80008af6:	47a2                	lw	a5,8(sp)
80008af8:	00a7c783          	lbu	a5,10(a5)
80008afc:	01f79713          	slli	a4,a5,0x1f
                  | ADC16_ADC_CFG0_ADC_AHB_EN_SET(config->adc_ahb_en)
80008b00:	47a2                	lw	a5,8(sp)
80008b02:	00b7c783          	lbu	a5,11(a5)
80008b06:	01d79693          	slli	a3,a5,0x1d
80008b0a:	200007b7          	lui	a5,0x20000
80008b0e:	8ff5                	and	a5,a5,a3
80008b10:	8fd9                	or	a5,a5,a4
                  | ADC16_ADC_CFG0_PORT3_REALTIME_SET(config->port3_realtime);
80008b12:	4722                	lw	a4,8(sp)
80008b14:	00874703          	lbu	a4,8(a4) # 20008 <__AHB_SRAM_segment_size__+0x18008>
80008b18:	8f5d                	or	a4,a4,a5
    ptr->ADC_CFG0 = ADC16_ADC_CFG0_SEL_SYNC_AHB_SET(config->sel_sync_ahb)
80008b1a:	46b2                	lw	a3,12(sp)
80008b1c:	6785                	lui	a5,0x1
80008b1e:	97b6                	add	a5,a5,a3
80008b20:	10e7a423          	sw	a4,264(a5) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>

    /* Set wait_dis */
    ptr->BUF_CFG0 = ADC16_BUF_CFG0_WAIT_DIS_SET(config->wait_dis);
80008b24:	47a2                	lw	a5,8(sp)
80008b26:	0097c783          	lbu	a5,9(a5)
80008b2a:	873e                	mv	a4,a5
80008b2c:	47b2                	lw	a5,12(sp)
80008b2e:	50e7a023          	sw	a4,1280(a5)

    /* Get input clock divider */
    clk_div_temp = ADC16_CONV_CFG1_CLOCK_DIVIDER_GET(ptr->CONV_CFG1);
80008b32:	4732                	lw	a4,12(sp)
80008b34:	6785                	lui	a5,0x1
80008b36:	97ba                	add	a5,a5,a4
80008b38:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008b3c:	8bbd                	andi	a5,a5,15
80008b3e:	ce3e                	sw	a5,28(sp)

    /* Set input clock divider temporarily */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008b40:	4732                	lw	a4,12(sp)
80008b42:	6785                	lui	a5,0x1
80008b44:	97ba                	add	a5,a5,a4
80008b46:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008b4a:	9bc1                	andi	a5,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
80008b4c:	0017e713          	ori	a4,a5,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008b50:	46b2                	lw	a3,12(sp)
80008b52:	6785                	lui	a5,0x1
80008b54:	97b6                	add	a5,a5,a3
80008b56:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008b5a:	4732                	lw	a4,12(sp)
80008b5c:	6785                	lui	a5,0x1
80008b5e:	97ba                	add	a5,a5,a4
80008b60:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008b64:	6785                	lui	a5,0x1
80008b66:	8f5d                	or	a4,a4,a5
80008b68:	46b2                	lw	a3,12(sp)
80008b6a:	6785                	lui	a5,0x1
80008b6c:	97b6                	add	a5,a5,a3
80008b6e:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Set end count */
    ptr->ADC16_CONFIG1 &= ~ADC16_ADC16_CONFIG1_COV_END_CNT_MASK;
80008b72:	4732                	lw	a4,12(sp)
80008b74:	6785                	lui	a5,0x1
80008b76:	97ba                	add	a5,a5,a4
80008b78:	4607a703          	lw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
80008b7c:	77f9                	lui	a5,0xffffe
80008b7e:	0ff78793          	addi	a5,a5,255 # ffffe0ff <__AHB_SRAM_segment_end__+0xfdf60ff>
80008b82:	8f7d                	and	a4,a4,a5
80008b84:	46b2                	lw	a3,12(sp)
80008b86:	6785                	lui	a5,0x1
80008b88:	97b6                	add	a5,a5,a3
80008b8a:	46e7a023          	sw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
    ptr->ADC16_CONFIG1 |= ADC16_ADC16_CONFIG1_COV_END_CNT_SET(ADC16_SOC_MAX_CONV_CLK_NUM - config->res + 1);
80008b8e:	4732                	lw	a4,12(sp)
80008b90:	6785                	lui	a5,0x1
80008b92:	97ba                	add	a5,a5,a4
80008b94:	4607a703          	lw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
80008b98:	47a2                	lw	a5,8(sp)
80008b9a:	0007c783          	lbu	a5,0(a5)
80008b9e:	86be                	mv	a3,a5
80008ba0:	47d9                	li	a5,22
80008ba2:	8f95                	sub	a5,a5,a3
80008ba4:	00879693          	slli	a3,a5,0x8
80008ba8:	6789                	lui	a5,0x2
80008baa:	f0078793          	addi	a5,a5,-256 # 1f00 <__NOR_CFG_OPTION_segment_size__+0x1300>
80008bae:	8ff5                	and	a5,a5,a3
80008bb0:	8f5d                	or	a4,a4,a5
80008bb2:	46b2                	lw	a3,12(sp)
80008bb4:	6785                	lui	a5,0x1
80008bb6:	97b6                	add	a5,a5,a3
80008bb8:	46e7a023          	sw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008bbc:	4732                	lw	a4,12(sp)
80008bbe:	6785                	lui	a5,0x1
80008bc0:	97ba                	add	a5,a5,a4
80008bc2:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008bc6:	77fd                	lui	a5,0xfffff
80008bc8:	17fd                	addi	a5,a5,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
80008bca:	8f7d                	and	a4,a4,a5
80008bcc:	46b2                	lw	a3,12(sp)
80008bce:	6785                	lui	a5,0x1
80008bd0:	97b6                	add	a5,a5,a3
80008bd2:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008bd6:	4732                	lw	a4,12(sp)
80008bd8:	6785                	lui	a5,0x1
80008bda:	97ba                	add	a5,a5,a4
80008bdc:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008be0:	ff07f713          	andi	a4,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
80008be4:	47f2                	lw	a5,28(sp)
80008be6:	8bbd                	andi	a5,a5,15
80008be8:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008bea:	46b2                	lw	a3,12(sp)
80008bec:	6785                	lui	a5,0x1
80008bee:	97b6                	add	a5,a5,a3
80008bf0:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Do a calibration */
    adc16_do_calibration(ptr);
80008bf4:	4532                	lw	a0,12(sp)
80008bf6:	3ebd                	jal	80008774 <adc16_do_calibration>

    return status_success;
80008bf8:	4781                	li	a5,0

80008bfa <.L22>:
}
80008bfa:	853e                	mv	a0,a5
80008bfc:	50b2                	lw	ra,44(sp)
80008bfe:	6145                	addi	sp,sp,48
80008c00:	8082                	ret

Disassembly of section .text.adc16_init_channel:

80008c02 <adc16_init_channel>:

hpm_stat_t adc16_init_channel(ADC16_Type *ptr, adc16_channel_config_t *config)
{
80008c02:	1141                	addi	sp,sp,-16
80008c04:	c62a                	sw	a0,12(sp)
80008c06:	c42e                	sw	a1,8(sp)
    /* Check the specified channel number */
    if (ADC16_IS_CHANNEL_INVALID(config->ch)) {
80008c08:	47a2                	lw	a5,8(sp)
80008c0a:	0007c703          	lbu	a4,0(a5)
80008c0e:	47bd                	li	a5,15
80008c10:	00e7f463          	bgeu	a5,a4,80008c18 <.L24>
        return status_invalid_argument;
80008c14:	4789                	li	a5,2
80008c16:	a849                	j	80008ca8 <.L25>

80008c18 <.L24>:
    }

    /* Check sample cycle */
    if (ADC16_IS_CHANNEL_SAMPLE_CYCLE_INVALID(config->sample_cycle)) {
80008c18:	47a2                	lw	a5,8(sp)
80008c1a:	479c                	lw	a5,8(a5)
80008c1c:	e399                	bnez	a5,80008c22 <.L26>
        return status_invalid_argument;
80008c1e:	4789                	li	a5,2
80008c20:	a061                	j	80008ca8 <.L25>

80008c22 <.L26>:
    }

    /* Set warning threshold */
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
80008c22:	47a2                	lw	a5,8(sp)
80008c24:	0027d783          	lhu	a5,2(a5)
80008c28:	07c2                	slli	a5,a5,0x10
                                           | ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDL_SET(config->thshdl);
80008c2a:	4722                	lw	a4,8(sp)
80008c2c:	00475703          	lhu	a4,4(a4)
80008c30:	86ba                	mv	a3,a4
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
80008c32:	4722                	lw	a4,8(sp)
80008c34:	00074703          	lbu	a4,0(a4)
80008c38:	863a                	mv	a2,a4
                                           | ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDL_SET(config->thshdl);
80008c3a:	00d7e733          	or	a4,a5,a3
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
80008c3e:	46b2                	lw	a3,12(sp)
80008c40:	0c060793          	addi	a5,a2,192
80008c44:	0792                	slli	a5,a5,0x4
80008c46:	97b6                	add	a5,a5,a3
80008c48:	c3d8                	sw	a4,4(a5)

    /* Set ADC sample cycles multiple */
    /* Set ADC sample cycles */
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
80008c4a:	47a2                	lw	a5,8(sp)
80008c4c:	0077c783          	lbu	a5,7(a5)
80008c50:	00979713          	slli	a4,a5,0x9
80008c54:	6785                	lui	a5,0x1
80008c56:	e0078793          	addi	a5,a5,-512 # e00 <__NOR_CFG_OPTION_segment_size__+0x200>
80008c5a:	8f7d                	and	a4,a4,a5
                                | ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SET(config->sample_cycle);
80008c5c:	47a2                	lw	a5,8(sp)
80008c5e:	479c                	lw	a5,8(a5)
80008c60:	1ff7f793          	andi	a5,a5,511
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
80008c64:	46a2                	lw	a3,8(sp)
80008c66:	0006c683          	lbu	a3,0(a3)
80008c6a:	8636                	mv	a2,a3
                                | ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SET(config->sample_cycle);
80008c6c:	8f5d                	or	a4,a4,a5
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
80008c6e:	46b2                	lw	a3,12(sp)
80008c70:	40060793          	addi	a5,a2,1024
80008c74:	078a                	slli	a5,a5,0x2
80008c76:	97b6                	add	a5,a5,a3
80008c78:	c398                	sw	a4,0(a5)

    /* Enable watchdog interrupt */
    if (config->wdog_int_en) {
80008c7a:	47a2                	lw	a5,8(sp)
80008c7c:	0067c783          	lbu	a5,6(a5)
80008c80:	c39d                	beqz	a5,80008ca6 <.L27>
        ptr->INT_EN |= 1 << config->ch;
80008c82:	4732                	lw	a4,12(sp)
80008c84:	6785                	lui	a5,0x1
80008c86:	97ba                	add	a5,a5,a4
80008c88:	1147a783          	lw	a5,276(a5) # 1114 <__NOR_CFG_OPTION_segment_size__+0x514>
80008c8c:	4722                	lw	a4,8(sp)
80008c8e:	00074703          	lbu	a4,0(a4)
80008c92:	86ba                	mv	a3,a4
80008c94:	4705                	li	a4,1
80008c96:	00d71733          	sll	a4,a4,a3
80008c9a:	8f5d                	or	a4,a4,a5
80008c9c:	46b2                	lw	a3,12(sp)
80008c9e:	6785                	lui	a5,0x1
80008ca0:	97b6                	add	a5,a5,a3
80008ca2:	10e7aa23          	sw	a4,276(a5) # 1114 <__NOR_CFG_OPTION_segment_size__+0x514>

80008ca6 <.L27>:
    }

    return status_success;
80008ca6:	4781                	li	a5,0

80008ca8 <.L25>:
}
80008ca8:	853e                	mv	a0,a5
80008caa:	0141                	addi	sp,sp,16
80008cac:	8082                	ret

Disassembly of section .text.adc16_set_pmt_config:

80008cae <adc16_set_pmt_config>:

    return status_success;
}

hpm_stat_t adc16_set_pmt_config(ADC16_Type *ptr, adc16_pmt_config_t *config)
{
80008cae:	1101                	addi	sp,sp,-32
80008cb0:	c62a                	sw	a0,12(sp)
80008cb2:	c42e                	sw	a1,8(sp)
    uint32_t temp = 0;
80008cb4:	ce02                	sw	zero,28(sp)

    /* Check the specified trigger length */
    if (ADC16_IS_TRIG_LEN_INVLAID(config->trig_len)) {
80008cb6:	47a2                	lw	a5,8(sp)
80008cb8:	0097c703          	lbu	a4,9(a5)
80008cbc:	4791                	li	a5,4
80008cbe:	00e7f463          	bgeu	a5,a4,80008cc6 <.L60>
        return status_invalid_argument;
80008cc2:	4789                	li	a5,2
80008cc4:	a851                	j	80008d58 <.L61>

80008cc6 <.L60>:
    }

    /* Check the trigger channel */
    if (ADC16_IS_TRIG_CH_INVLAID(config->trig_ch)) {
80008cc6:	47a2                	lw	a5,8(sp)
80008cc8:	0087c703          	lbu	a4,8(a5)
80008ccc:	47ad                	li	a5,11
80008cce:	00e7f463          	bgeu	a5,a4,80008cd6 <.L62>
        return status_invalid_argument;
80008cd2:	4789                	li	a5,2
80008cd4:	a051                	j	80008d58 <.L61>

80008cd6 <.L62>:
    }

    temp |= ADC16_CONFIG_TRIG_LEN_SET(config->trig_len - 1);
80008cd6:	47a2                	lw	a5,8(sp)
80008cd8:	0097c783          	lbu	a5,9(a5)
80008cdc:	17fd                	addi	a5,a5,-1
80008cde:	07fa                	slli	a5,a5,0x1e
80008ce0:	4772                	lw	a4,28(sp)
80008ce2:	8fd9                	or	a5,a5,a4
80008ce4:	ce3e                	sw	a5,28(sp)

80008ce6 <.LBB3>:

    for (int i = 0; i < config->trig_len; i++) {
80008ce6:	cc02                	sw	zero,24(sp)
80008ce8:	a881                	j	80008d38 <.L63>

80008cea <.L65>:
        if (ADC16_IS_CHANNEL_INVALID(config->adc_ch[i])) {
80008cea:	4722                	lw	a4,8(sp)
80008cec:	47e2                	lw	a5,24(sp)
80008cee:	97ba                	add	a5,a5,a4
80008cf0:	0047c703          	lbu	a4,4(a5)
80008cf4:	47bd                	li	a5,15
80008cf6:	00e7f463          	bgeu	a5,a4,80008cfe <.L64>
            return status_invalid_argument;
80008cfa:	4789                	li	a5,2
80008cfc:	a8b1                	j	80008d58 <.L61>

80008cfe <.L64>:
        }

        temp |= config->inten[i] << (ADC16_CONFIG_INTEN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE)
80008cfe:	4722                	lw	a4,8(sp)
80008d00:	47e2                	lw	a5,24(sp)
80008d02:	97ba                	add	a5,a5,a4
80008d04:	0007c783          	lbu	a5,0(a5)
80008d08:	873e                	mv	a4,a5
80008d0a:	47e2                	lw	a5,24(sp)
80008d0c:	078e                	slli	a5,a5,0x3
80008d0e:	0795                	addi	a5,a5,5
80008d10:	00f71733          	sll	a4,a4,a5
             |  config->adc_ch[i] << (ADC16_CONFIG_CHAN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE);
80008d14:	46a2                	lw	a3,8(sp)
80008d16:	47e2                	lw	a5,24(sp)
80008d18:	97b6                	add	a5,a5,a3
80008d1a:	0047c783          	lbu	a5,4(a5)
80008d1e:	86be                	mv	a3,a5
80008d20:	47e2                	lw	a5,24(sp)
80008d22:	078e                	slli	a5,a5,0x3
80008d24:	00f697b3          	sll	a5,a3,a5
80008d28:	8fd9                	or	a5,a5,a4
80008d2a:	873e                	mv	a4,a5
        temp |= config->inten[i] << (ADC16_CONFIG_INTEN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE)
80008d2c:	47f2                	lw	a5,28(sp)
80008d2e:	8fd9                	or	a5,a5,a4
80008d30:	ce3e                	sw	a5,28(sp)
    for (int i = 0; i < config->trig_len; i++) {
80008d32:	47e2                	lw	a5,24(sp)
80008d34:	0785                	addi	a5,a5,1
80008d36:	cc3e                	sw	a5,24(sp)

80008d38 <.L63>:
80008d38:	47a2                	lw	a5,8(sp)
80008d3a:	0097c783          	lbu	a5,9(a5)
80008d3e:	873e                	mv	a4,a5
80008d40:	47e2                	lw	a5,24(sp)
80008d42:	fae7c4e3          	blt	a5,a4,80008cea <.L65>

80008d46 <.LBE3>:
    }

    ptr->CONFIG[config->trig_ch] = temp;
80008d46:	47a2                	lw	a5,8(sp)
80008d48:	0087c783          	lbu	a5,8(a5)
80008d4c:	4732                	lw	a4,12(sp)
80008d4e:	078a                	slli	a5,a5,0x2
80008d50:	97ba                	add	a5,a5,a4
80008d52:	4772                	lw	a4,28(sp)
80008d54:	c398                	sw	a4,0(a5)

    return status_success;
80008d56:	4781                	li	a5,0

80008d58 <.L61>:
}
80008d58:	853e                	mv	a0,a5
80008d5a:	6105                	addi	sp,sp,32
80008d5c:	8082                	ret

Disassembly of section .text.adc16_enable_pmt_queue:

80008d5e <adc16_enable_pmt_queue>:
    return status_success;
#endif
}

hpm_stat_t adc16_enable_pmt_queue(ADC16_Type *ptr, uint8_t trig_ch)
{
80008d5e:	1141                	addi	sp,sp,-16
80008d60:	c62a                	sw	a0,12(sp)
80008d62:	87ae                	mv	a5,a1
80008d64:	00f105a3          	sb	a5,11(sp)
    (void) ptr;
    /* Check the specified trigger channel */
    if (ADC16_IS_TRIG_CH_INVLAID(trig_ch)) {
80008d68:	00b14703          	lbu	a4,11(sp)
80008d6c:	47ad                	li	a5,11
80008d6e:	00e7f463          	bgeu	a5,a4,80008d76 <.L70>
        return status_invalid_argument;
80008d72:	4789                	li	a5,2
80008d74:	a005                	j	80008d94 <.L71>

80008d76 <.L70>:
    }

#if defined(ADC_SOC_PREEMPT_ENABLE_CTRL_SUPPORT) && ADC_SOC_PREEMPT_ENABLE_CTRL_SUPPORT
    /* Set queue enable control */
    ptr->CONFIG[trig_ch] |= ADC16_CONFIG_QUEUE_EN_MASK;
80008d76:	00b14783          	lbu	a5,11(sp)
80008d7a:	4732                	lw	a4,12(sp)
80008d7c:	078a                	slli	a5,a5,0x2
80008d7e:	97ba                	add	a5,a5,a4
80008d80:	4398                	lw	a4,0(a5)
80008d82:	00b14783          	lbu	a5,11(sp)
80008d86:	04076713          	ori	a4,a4,64
80008d8a:	46b2                	lw	a3,12(sp)
80008d8c:	078a                	slli	a5,a5,0x2
80008d8e:	97b6                	add	a5,a5,a3
80008d90:	c398                	sw	a4,0(a5)
#endif

    return status_success;
80008d92:	4781                	li	a5,0

80008d94 <.L71>:
}
80008d94:	853e                	mv	a0,a5
80008d96:	0141                	addi	sp,sp,16
80008d98:	8082                	ret

Disassembly of section .text.pcfg_dcdc_set_voltage:

80008d9a <pcfg_dcdc_set_voltage>:
{
80008d9a:	1101                	addi	sp,sp,-32
80008d9c:	c62a                	sw	a0,12(sp)
80008d9e:	87ae                	mv	a5,a1
80008da0:	00f11523          	sh	a5,10(sp)
    hpm_stat_t stat = status_success;
80008da4:	ce02                	sw	zero,28(sp)
    if ((mv < PCFG_SOC_DCDC_MIN_VOLTAGE_IN_MV) || (mv > PCFG_SOC_DCDC_MAX_VOLTAGE_IN_MV)) {
80008da6:	00a15703          	lhu	a4,10(sp)
80008daa:	25700793          	li	a5,599
80008dae:	00e7f863          	bgeu	a5,a4,80008dbe <.L26>
80008db2:	00a15703          	lhu	a4,10(sp)
80008db6:	55f00793          	li	a5,1375
80008dba:	00e7f463          	bgeu	a5,a4,80008dc2 <.L27>

80008dbe <.L26>:
        return status_invalid_argument;
80008dbe:	4789                	li	a5,2
80008dc0:	a831                	j	80008ddc <.L28>

80008dc2 <.L27>:
    ptr->DCDC_MODE = (ptr->DCDC_MODE & ~PCFG_DCDC_MODE_VOLT_MASK) | PCFG_DCDC_MODE_VOLT_SET(mv);
80008dc2:	47b2                	lw	a5,12(sp)
80008dc4:	4b98                	lw	a4,16(a5)
80008dc6:	77fd                	lui	a5,0xfffff
80008dc8:	8f7d                	and	a4,a4,a5
80008dca:	00a15683          	lhu	a3,10(sp)
80008dce:	6785                	lui	a5,0x1
80008dd0:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80008dd2:	8ff5                	and	a5,a5,a3
80008dd4:	8f5d                	or	a4,a4,a5
80008dd6:	47b2                	lw	a5,12(sp)
80008dd8:	cb98                	sw	a4,16(a5)
    return stat;
80008dda:	47f2                	lw	a5,28(sp)

80008ddc <.L28>:
}
80008ddc:	853e                	mv	a0,a5
80008dde:	6105                	addi	sp,sp,32
80008de0:	8082                	ret

Disassembly of section .text.qeiv2_config_z_phase_counter_mode:

80008de2 <qeiv2_config_z_phase_counter_mode>:
{
80008de2:	1141                	addi	sp,sp,-16
80008de4:	c62a                	sw	a0,12(sp)
80008de6:	87ae                	mv	a5,a1
80008de8:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_ZCNTCFG_MASK) | QEIV2_CR_ZCNTCFG_SET(mode);
80008dec:	47b2                	lw	a5,12(sp)
80008dee:	4398                	lw	a4,0(a5)
80008df0:	ffc007b7          	lui	a5,0xffc00
80008df4:	17fd                	addi	a5,a5,-1 # ffbfffff <__AHB_SRAM_segment_end__+0xf9f7fff>
80008df6:	8f7d                	and	a4,a4,a5
80008df8:	00b14783          	lbu	a5,11(sp)
80008dfc:	01679693          	slli	a3,a5,0x16
80008e00:	004007b7          	lui	a5,0x400
80008e04:	8ff5                	and	a5,a5,a3
80008e06:	8f5d                	or	a4,a4,a5
80008e08:	47b2                	lw	a5,12(sp)
80008e0a:	c398                	sw	a4,0(a5)
}
80008e0c:	0001                	nop
80008e0e:	0141                	addi	sp,sp,16
80008e10:	8082                	ret

Disassembly of section .text.qeiv2_config_z_phase_calibration:

80008e12 <qeiv2_config_z_phase_calibration>:
{
80008e12:	1101                	addi	sp,sp,-32
80008e14:	c62a                	sw	a0,12(sp)
80008e16:	c42e                	sw	a1,8(sp)
80008e18:	87b2                	mv	a5,a2
80008e1a:	8736                	mv	a4,a3
80008e1c:	00f103a3          	sb	a5,7(sp)
80008e20:	87ba                	mv	a5,a4
80008e22:	00f10323          	sb	a5,6(sp)
    uint32_t tmp = qeiv2_x->CR;
80008e26:	47b2                	lw	a5,12(sp)
80008e28:	439c                	lw	a5,0(a5)
80008e2a:	ce3e                	sw	a5,28(sp)
    qeiv2_x->PHIDX = QEIV2_PHIDX_PHIDX_SET(phidx);
80008e2c:	47b2                	lw	a5,12(sp)
80008e2e:	4722                	lw	a4,8(sp)
80008e30:	c7d8                	sw	a4,12(a5)
    if (enable) {
80008e32:	00714783          	lbu	a5,7(sp)
80008e36:	c799                	beqz	a5,80008e44 <.L8>
        tmp |= QEIV2_CR_PHCALIZ_MASK;
80008e38:	4772                	lw	a4,28(sp)
80008e3a:	002007b7          	lui	a5,0x200
80008e3e:	8fd9                	or	a5,a5,a4
80008e40:	ce3e                	sw	a5,28(sp)
80008e42:	a039                	j	80008e50 <.L9>

80008e44 <.L8>:
        tmp &= ~QEIV2_CR_PHCALIZ_MASK;
80008e44:	4772                	lw	a4,28(sp)
80008e46:	ffe007b7          	lui	a5,0xffe00
80008e4a:	17fd                	addi	a5,a5,-1 # ffdfffff <__AHB_SRAM_segment_end__+0xfbf7fff>
80008e4c:	8ff9                	and	a5,a5,a4
80008e4e:	ce3e                	sw	a5,28(sp)

80008e50 <.L9>:
    if (ignore_ab) {
80008e50:	00614783          	lbu	a5,6(sp)
80008e54:	c799                	beqz	a5,80008e62 <.L10>
        tmp |= QEIV2_CR_Z_ONLY_EN_MASK;
80008e56:	4772                	lw	a4,28(sp)
80008e58:	001007b7          	lui	a5,0x100
80008e5c:	8fd9                	or	a5,a5,a4
80008e5e:	ce3e                	sw	a5,28(sp)
80008e60:	a039                	j	80008e6e <.L11>

80008e62 <.L10>:
        tmp &= ~QEIV2_CR_Z_ONLY_EN_MASK;
80008e62:	4772                	lw	a4,28(sp)
80008e64:	fff007b7          	lui	a5,0xfff00
80008e68:	17fd                	addi	a5,a5,-1 # ffefffff <__AHB_SRAM_segment_end__+0xfcf7fff>
80008e6a:	8ff9                	and	a5,a5,a4
80008e6c:	ce3e                	sw	a5,28(sp)

80008e6e <.L11>:
    qeiv2_x->CR = tmp;
80008e6e:	47b2                	lw	a5,12(sp)
80008e70:	4772                	lw	a4,28(sp)
80008e72:	c398                	sw	a4,0(a5)
}
80008e74:	0001                	nop
80008e76:	6105                	addi	sp,sp,32
80008e78:	8082                	ret

Disassembly of section .text.qeiv2_set_work_mode:

80008e7a <qeiv2_set_work_mode>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] mode @ref qeiv2_work_mode_t
 */
static inline void qeiv2_set_work_mode(QEIV2_Type *qeiv2_x, qeiv2_work_mode_t mode)
{
80008e7a:	1141                	addi	sp,sp,-16
80008e7c:	c62a                	sw	a0,12(sp)
80008e7e:	87ae                	mv	a5,a1
80008e80:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_ENCTYP_MASK) | QEIV2_CR_ENCTYP_SET(mode);
80008e84:	47b2                	lw	a5,12(sp)
80008e86:	439c                	lw	a5,0(a5)
80008e88:	ff87f713          	andi	a4,a5,-8
80008e8c:	00b14783          	lbu	a5,11(sp)
80008e90:	8b9d                	andi	a5,a5,7
80008e92:	8f5d                	or	a4,a4,a5
80008e94:	47b2                	lw	a5,12(sp)
80008e96:	c398                	sw	a4,0(a5)
}
80008e98:	0001                	nop
80008e9a:	0141                	addi	sp,sp,16
80008e9c:	8082                	ret

Disassembly of section .text.qeiv2_config_abz_uvw_signal_edge:

80008e9e <qeiv2_config_abz_uvw_signal_edge>:
 * @param[in] sigz_en enable signal Z/W
 * @param[in] posedge_en enable rise edge
 * @param[in] negedge_en enable fall edge
 */
static inline void qeiv2_config_abz_uvw_signal_edge(QEIV2_Type *qeiv2_x, bool siga_en, bool sigb_en, bool sigz_en, bool posedge_en, bool negedge_en)
{
80008e9e:	1141                	addi	sp,sp,-16
80008ea0:	c62a                	sw	a0,12(sp)
80008ea2:	852e                	mv	a0,a1
80008ea4:	85b2                	mv	a1,a2
80008ea6:	8636                	mv	a2,a3
80008ea8:	86ba                	mv	a3,a4
80008eaa:	873e                	mv	a4,a5
80008eac:	87aa                	mv	a5,a0
80008eae:	00f105a3          	sb	a5,11(sp)
80008eb2:	87ae                	mv	a5,a1
80008eb4:	00f10523          	sb	a5,10(sp)
80008eb8:	87b2                	mv	a5,a2
80008eba:	00f104a3          	sb	a5,9(sp)
80008ebe:	87b6                	mv	a5,a3
80008ec0:	00f10423          	sb	a5,8(sp)
80008ec4:	87ba                	mv	a5,a4
80008ec6:	00f103a3          	sb	a5,7(sp)
    qeiv2_x->QEI_CFG = (qeiv2_x->QEI_CFG & ~(QEIV2_QEI_CFG_SIGA_EN_MASK | QEIV2_QEI_CFG_SIGB_EN_MASK | QEIV2_QEI_CFG_SIGZ_EN_MASK
80008eca:	47b2                	lw	a5,12(sp)
80008ecc:	1007a783          	lw	a5,256(a5)
80008ed0:	fe07f713          	andi	a4,a5,-32
                                           | QEIV2_QEI_CFG_POSIDGE_EN_MASK | QEIV2_QEI_CFG_NEGEDGE_EN_MASK))
                     | (QEIV2_QEI_CFG_SIGA_EN_SET(siga_en) | QEIV2_QEI_CFG_SIGB_EN_SET(sigb_en) | QEIV2_QEI_CFG_SIGZ_EN_SET(sigz_en)
80008ed4:	00b14683          	lbu	a3,11(sp)
80008ed8:	00a14783          	lbu	a5,10(sp)
80008edc:	0786                	slli	a5,a5,0x1
80008ede:	8b89                	andi	a5,a5,2
80008ee0:	8edd                	or	a3,a3,a5
80008ee2:	00914783          	lbu	a5,9(sp)
80008ee6:	078a                	slli	a5,a5,0x2
80008ee8:	8b91                	andi	a5,a5,4
80008eea:	8edd                	or	a3,a3,a5
                     | QEIV2_QEI_CFG_POSIDGE_EN_SET(posedge_en) | QEIV2_QEI_CFG_NEGEDGE_EN_SET(negedge_en));
80008eec:	00814783          	lbu	a5,8(sp)
80008ef0:	078e                	slli	a5,a5,0x3
80008ef2:	8ba1                	andi	a5,a5,8
80008ef4:	8edd                	or	a3,a3,a5
80008ef6:	00714783          	lbu	a5,7(sp)
80008efa:	0792                	slli	a5,a5,0x4
80008efc:	8bc1                	andi	a5,a5,16
80008efe:	8fd5                	or	a5,a5,a3
                     | (QEIV2_QEI_CFG_SIGA_EN_SET(siga_en) | QEIV2_QEI_CFG_SIGB_EN_SET(sigb_en) | QEIV2_QEI_CFG_SIGZ_EN_SET(sigz_en)
80008f00:	8f5d                	or	a4,a4,a5
    qeiv2_x->QEI_CFG = (qeiv2_x->QEI_CFG & ~(QEIV2_QEI_CFG_SIGA_EN_MASK | QEIV2_QEI_CFG_SIGB_EN_MASK | QEIV2_QEI_CFG_SIGZ_EN_MASK
80008f02:	47b2                	lw	a5,12(sp)
80008f04:	10e7a023          	sw	a4,256(a5)
}
80008f08:	0001                	nop
80008f0a:	0141                	addi	sp,sp,16
80008f0c:	8082                	ret

Disassembly of section .text.console_init:

80008f0e <console_init>:
#include "hpm_uart_drv.h"

static UART_Type* g_console_uart = NULL;

hpm_stat_t console_init(console_config_t *cfg)
{
80008f0e:	7139                	addi	sp,sp,-64
80008f10:	de06                	sw	ra,60(sp)
80008f12:	c62a                	sw	a0,12(sp)
    hpm_stat_t stat = status_fail;
80008f14:	4785                	li	a5,1
80008f16:	d63e                	sw	a5,44(sp)

    /* disable buffer in standard library */
    setvbuf(stdin, NULL, _IONBF, 0);
80008f18:	012007b7          	lui	a5,0x1200
80008f1c:	04c7a783          	lw	a5,76(a5) # 120004c <stdin>
80008f20:	4681                	li	a3,0
80008f22:	4609                	li	a2,2
80008f24:	4581                	li	a1,0
80008f26:	853e                	mv	a0,a5
80008f28:	2c41                	jal	800091b8 <setvbuf>
    setvbuf(stdout, NULL, _IONBF, 0);
80008f2a:	012007b7          	lui	a5,0x1200
80008f2e:	0487a783          	lw	a5,72(a5) # 1200048 <stdout>
80008f32:	4681                	li	a3,0
80008f34:	4609                	li	a2,2
80008f36:	4581                	li	a1,0
80008f38:	853e                	mv	a0,a5
80008f3a:	2cbd                	jal	800091b8 <setvbuf>

    if (cfg->type == CONSOLE_TYPE_UART) {
80008f3c:	47b2                	lw	a5,12(sp)
80008f3e:	439c                	lw	a5,0(a5)
80008f40:	eba1                	bnez	a5,80008f90 <.L2>

80008f42 <.LBB2>:
        uart_config_t config = {0};
80008f42:	c802                	sw	zero,16(sp)
80008f44:	ca02                	sw	zero,20(sp)
80008f46:	cc02                	sw	zero,24(sp)
80008f48:	ce02                	sw	zero,28(sp)
80008f4a:	d002                	sw	zero,32(sp)
80008f4c:	d202                	sw	zero,36(sp)
80008f4e:	d402                	sw	zero,40(sp)
        uart_default_config((UART_Type *)cfg->base, &config);
80008f50:	47b2                	lw	a5,12(sp)
80008f52:	43dc                	lw	a5,4(a5)
80008f54:	873e                	mv	a4,a5
80008f56:	081c                	addi	a5,sp,16
80008f58:	85be                	mv	a1,a5
80008f5a:	853a                	mv	a0,a4
80008f5c:	d53fe0ef          	jal	80007cae <uart_default_config>
        config.src_freq_in_hz = cfg->src_freq_in_hz;
80008f60:	47b2                	lw	a5,12(sp)
80008f62:	479c                	lw	a5,8(a5)
80008f64:	c83e                	sw	a5,16(sp)
        config.baudrate = cfg->baudrate;
80008f66:	47b2                	lw	a5,12(sp)
80008f68:	47dc                	lw	a5,12(a5)
80008f6a:	ca3e                	sw	a5,20(sp)
        stat = uart_init((UART_Type *)cfg->base, &config);
80008f6c:	47b2                	lw	a5,12(sp)
80008f6e:	43dc                	lw	a5,4(a5)
80008f70:	873e                	mv	a4,a5
80008f72:	081c                	addi	a5,sp,16
80008f74:	85be                	mv	a1,a5
80008f76:	853a                	mv	a0,a4
80008f78:	db9fb0ef          	jal	80004d30 <uart_init>
80008f7c:	d62a                	sw	a0,44(sp)
        if (status_success == stat) {
80008f7e:	57b2                	lw	a5,44(sp)
80008f80:	eb81                	bnez	a5,80008f90 <.L2>
            g_console_uart = (UART_Type *)cfg->base;
80008f82:	47b2                	lw	a5,12(sp)
80008f84:	43dc                	lw	a5,4(a5)
80008f86:	873e                	mv	a4,a5
80008f88:	012007b7          	lui	a5,0x1200
80008f8c:	02e7a223          	sw	a4,36(a5) # 1200024 <g_console_uart>

80008f90 <.L2>:
        }
    }

    return stat;
80008f90:	57b2                	lw	a5,44(sp)
}
80008f92:	853e                	mv	a0,a5
80008f94:	50f2                	lw	ra,60(sp)
80008f96:	6121                	addi	sp,sp,64
80008f98:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_write:

80008f9a <__SEGGER_RTL_X_file_write>:
__attribute__((used)) FILE *stdin  = &__SEGGER_RTL_stdin_file;  /* NOTE: Provide implementation of stdin for RTL. */
__attribute__((used)) FILE *stdout = &__SEGGER_RTL_stdout_file; /* NOTE: Provide implementation of stdout for RTL. */
__attribute__((used)) FILE *stderr = &__SEGGER_RTL_stderr_file; /* NOTE: Provide implementation of stderr for RTL. */

__attribute__((used)) int __SEGGER_RTL_X_file_write(__SEGGER_RTL_FILE *file, const char *data, unsigned int size)
{
80008f9a:	7179                	addi	sp,sp,-48
80008f9c:	d606                	sw	ra,44(sp)
80008f9e:	c62a                	sw	a0,12(sp)
80008fa0:	c42e                	sw	a1,8(sp)
80008fa2:	c232                	sw	a2,4(sp)
    unsigned int count;
    (void)file;
    for (count = 0; count < size; count++) {
80008fa4:	ce02                	sw	zero,28(sp)
80008fa6:	a0b9                	j	80008ff4 <.L13>

80008fa8 <.L17>:
        if (data[count] == '\n') {
80008fa8:	4722                	lw	a4,8(sp)
80008faa:	47f2                	lw	a5,28(sp)
80008fac:	97ba                	add	a5,a5,a4
80008fae:	0007c703          	lbu	a4,0(a5)
80008fb2:	47a9                	li	a5,10
80008fb4:	00f71d63          	bne	a4,a5,80008fce <.L20>
            while (status_success != uart_send_byte(g_console_uart, '\r')) {
80008fb8:	0001                	nop

80008fba <.L15>:
80008fba:	012007b7          	lui	a5,0x1200
80008fbe:	0247a783          	lw	a5,36(a5) # 1200024 <g_console_uart>
80008fc2:	45b5                	li	a1,13
80008fc4:	853e                	mv	a0,a5
80008fc6:	f37fb0ef          	jal	80004efc <uart_send_byte>
80008fca:	87aa                	mv	a5,a0
80008fcc:	f7fd                	bnez	a5,80008fba <.L15>

80008fce <.L20>:
            }
        }
        while (status_success != uart_send_byte(g_console_uart, data[count])) {
80008fce:	0001                	nop

80008fd0 <.L16>:
80008fd0:	012007b7          	lui	a5,0x1200
80008fd4:	0247a683          	lw	a3,36(a5) # 1200024 <g_console_uart>
80008fd8:	4722                	lw	a4,8(sp)
80008fda:	47f2                	lw	a5,28(sp)
80008fdc:	97ba                	add	a5,a5,a4
80008fde:	0007c783          	lbu	a5,0(a5)
80008fe2:	85be                	mv	a1,a5
80008fe4:	8536                	mv	a0,a3
80008fe6:	f17fb0ef          	jal	80004efc <uart_send_byte>
80008fea:	87aa                	mv	a5,a0
80008fec:	f3f5                	bnez	a5,80008fd0 <.L16>
    for (count = 0; count < size; count++) {
80008fee:	47f2                	lw	a5,28(sp)
80008ff0:	0785                	addi	a5,a5,1
80008ff2:	ce3e                	sw	a5,28(sp)

80008ff4 <.L13>:
80008ff4:	4772                	lw	a4,28(sp)
80008ff6:	4792                	lw	a5,4(sp)
80008ff8:	faf768e3          	bltu	a4,a5,80008fa8 <.L17>
        }
    }
    while (status_success != uart_flush(g_console_uart)) {
80008ffc:	0001                	nop

80008ffe <.L18>:
80008ffe:	012007b7          	lui	a5,0x1200
80009002:	0247a783          	lw	a5,36(a5) # 1200024 <g_console_uart>
80009006:	853e                	mv	a0,a5
80009008:	f9ffe0ef          	jal	80007fa6 <uart_flush>
8000900c:	87aa                	mv	a5,a0
8000900e:	fbe5                	bnez	a5,80008ffe <.L18>
    }
    return count;
80009010:	47f2                	lw	a5,28(sp)

}
80009012:	853e                	mv	a0,a5
80009014:	50b2                	lw	ra,44(sp)
80009016:	6145                	addi	sp,sp,48
80009018:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_stat:

8000901a <__SEGGER_RTL_X_file_stat>:
    }
    return 1;
}

__attribute__((used)) int __SEGGER_RTL_X_file_stat(__SEGGER_RTL_FILE *stream)
{
8000901a:	1141                	addi	sp,sp,-16
8000901c:	c62a                	sw	a0,12(sp)
    (void) stream;
    return 0;
8000901e:	4781                	li	a5,0
}
80009020:	853e                	mv	a0,a5
80009022:	0141                	addi	sp,sp,16
80009024:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_bufsize:

80009026 <__SEGGER_RTL_X_file_bufsize>:

__attribute__((used)) int __SEGGER_RTL_X_file_bufsize(__SEGGER_RTL_FILE *stream)
{
80009026:	1141                	addi	sp,sp,-16
80009028:	c62a                	sw	a0,12(sp)
    (void) stream;
    return 1;
8000902a:	4785                	li	a5,1
}
8000902c:	853e                	mv	a0,a5
8000902e:	0141                	addi	sp,sp,16
80009030:	8082                	ret

Disassembly of section .text.qeiv2_get_current_count:

80009032 <qeiv2_get_current_count>:
{
80009032:	1141                	addi	sp,sp,-16
80009034:	c62a                	sw	a0,12(sp)
80009036:	87ae                	mv	a5,a1
80009038:	00f105a3          	sb	a5,11(sp)
    return *(&qeiv2_x->COUNT[QEIV2_COUNT_CURRENT].Z + type);
8000903c:	47b2                	lw	a5,12(sp)
8000903e:	03078713          	addi	a4,a5,48
80009042:	00b14783          	lbu	a5,11(sp)
80009046:	078a                	slli	a5,a5,0x2
80009048:	97ba                	add	a5,a5,a4
8000904a:	439c                	lw	a5,0(a5)
}
8000904c:	853e                	mv	a0,a5
8000904e:	0141                	addi	sp,sp,16
80009050:	8082                	ret

Disassembly of section .text.qeiv2_get_current_phase_phcnt:

80009052 <qeiv2_get_current_phase_phcnt>:
{
80009052:	1101                	addi	sp,sp,-32
80009054:	ce06                	sw	ra,28(sp)
80009056:	c62a                	sw	a0,12(sp)
    return QEIV2_COUNT_PH_PHCNT_GET(qeiv2_get_current_count(qeiv2_x, qeiv2_counter_type_phase));
80009058:	4585                	li	a1,1
8000905a:	4532                	lw	a0,12(sp)
8000905c:	3fd9                	jal	80009032 <qeiv2_get_current_count>
8000905e:	872a                	mv	a4,a0
80009060:	002007b7          	lui	a5,0x200
80009064:	17fd                	addi	a5,a5,-1 # 1fffff <__AXI_SRAM_segment_size__+0x17ffff>
80009066:	8ff9                	and	a5,a5,a4
}
80009068:	853e                	mv	a0,a5
8000906a:	40f2                	lw	ra,28(sp)
8000906c:	6105                	addi	sp,sp,32
8000906e:	8082                	ret

Disassembly of section .text.libc.__riscv_save_12:

80009070 <__riscv_save_12>:
80009070:	7139                	addi	sp,sp,-64
80009072:	4301                	li	t1,0
80009074:	c66e                	sw	s11,12(sp)
80009076:	a019                	j	8000907c <.L__riscv_save_s10_down>

80009078 <__riscv_save_10>:
80009078:	7139                	addi	sp,sp,-64
8000907a:	4341                	li	t1,16

8000907c <.L__riscv_save_s10_down>:
8000907c:	c86a                	sw	s10,16(sp)
8000907e:	ca66                	sw	s9,20(sp)
80009080:	cc62                	sw	s8,24(sp)
80009082:	ce5e                	sw	s7,28(sp)
80009084:	a021                	j	8000908c <.L__riscv_save_s6_down>

80009086 <__riscv_save_4>:
80009086:	7139                	addi	sp,sp,-64
80009088:	02000313          	li	t1,32

8000908c <.L__riscv_save_s6_down>:
8000908c:	d05a                	sw	s6,32(sp)
8000908e:	d256                	sw	s5,36(sp)
80009090:	d452                	sw	s4,40(sp)
80009092:	d64e                	sw	s3,44(sp)
80009094:	d84a                	sw	s2,48(sp)
80009096:	da26                	sw	s1,52(sp)
80009098:	dc22                	sw	s0,56(sp)
8000909a:	de06                	sw	ra,60(sp)
8000909c:	911a                	add	sp,sp,t1
8000909e:	8282                	jr	t0

Disassembly of section .text.libc.__riscv_restore_12:

800090a0 <__riscv_restore_12>:
800090a0:	4db2                	lw	s11,12(sp)
800090a2:	0141                	addi	sp,sp,16

800090a4 <__riscv_restore_11>:
800090a4:	4d02                	lw	s10,0(sp)

800090a6 <__riscv_restore_10>:
800090a6:	4c92                	lw	s9,4(sp)

800090a8 <__riscv_restore_9>:
800090a8:	4c22                	lw	s8,8(sp)

800090aa <__riscv_restore_8>:
800090aa:	4bb2                	lw	s7,12(sp)
800090ac:	0141                	addi	sp,sp,16

800090ae <__riscv_restore_7>:
800090ae:	4b02                	lw	s6,0(sp)

800090b0 <__riscv_restore_6>:
800090b0:	4a92                	lw	s5,4(sp)

800090b2 <__riscv_restore_5>:
800090b2:	4a22                	lw	s4,8(sp)

800090b4 <__riscv_restore_4>:
800090b4:	49b2                	lw	s3,12(sp)
800090b6:	0141                	addi	sp,sp,16

800090b8 <__riscv_restore_3>:
800090b8:	4902                	lw	s2,0(sp)

800090ba <__riscv_restore_2>:
800090ba:	4492                	lw	s1,4(sp)

800090bc <__riscv_restore_1>:
800090bc:	4422                	lw	s0,8(sp)

800090be <__riscv_restore_0>:
800090be:	40b2                	lw	ra,12(sp)
800090c0:	0141                	addi	sp,sp,16
800090c2:	8082                	ret

Disassembly of section .text.libc.itoa:

800090c4 <itoa>:
800090c4:	1141                	addi	sp,sp,-16
800090c6:	c606                	sw	ra,12(sp)
800090c8:	c422                	sw	s0,8(sp)
800090ca:	842e                	mv	s0,a1
800090cc:	00055963          	bgez	a0,800090de <itoa+0x1a>
800090d0:	45a9                	li	a1,10
800090d2:	00b61663          	bne	a2,a1,800090de <itoa+0x1a>
800090d6:	4629                	li	a2,10
800090d8:	4685                	li	a3,1
800090da:	85a2                	mv	a1,s0
800090dc:	a019                	j	800090e2 <itoa+0x1e>
800090de:	85a2                	mv	a1,s0
800090e0:	4681                	li	a3,0
800090e2:	fc2fc0ef          	jal	800058a4 <__SEGGER_RTL_xtoa>
800090e6:	8522                	mv	a0,s0
800090e8:	40b2                	lw	ra,12(sp)
800090ea:	4422                	lw	s0,8(sp)
800090ec:	0141                	addi	sp,sp,16
800090ee:	8082                	ret

Disassembly of section .text.libc.abort:

800090f0 <abort>:
800090f0:	1141                	addi	sp,sp,-16
800090f2:	c606                	sw	ra,12(sp)
800090f4:	4501                	li	a0,0
800090f6:	2011                	jal	800090fa <raise>
800090f8:	bff5                	j	800090f4 <abort+0x4>

Disassembly of section .text.libc.raise:

800090fa <raise>:
800090fa:	1141                	addi	sp,sp,-16
800090fc:	c606                	sw	ra,12(sp)
800090fe:	4615                	li	a2,5
80009100:	55fd                	li	a1,-1
80009102:	04a66163          	bltu	a2,a0,80009144 <raise+0x4a>
80009106:	00251693          	slli	a3,a0,0x2
8000910a:	01200637          	lui	a2,0x1200
8000910e:	00060613          	mv	a2,a2
80009112:	96b2                	add	a3,a3,a2
80009114:	4290                	lw	a2,0(a3)
80009116:	80006737          	lui	a4,0x80006
8000911a:	96070713          	addi	a4,a4,-1696 # 80005960 <__SEGGER_RTL_SIGNAL_SIG_IGN>
8000911e:	c298                	sw	a4,0(a3)
80009120:	c615                	beqz	a2,8000914c <raise+0x52>
80009122:	800067b7          	lui	a5,0x80006
80009126:	95e78793          	addi	a5,a5,-1698 # 8000595e <__SEGGER_RTL_SIGNAL_SIG_ERR>
8000912a:	00f60d63          	beq	a2,a5,80009144 <raise+0x4a>
8000912e:	00e60a63          	beq	a2,a4,80009142 <raise+0x48>
80009132:	800065b7          	lui	a1,0x80006
80009136:	95c58593          	addi	a1,a1,-1700 # 8000595c <__SEGGER_RTL_SIGNAL_SIG_DFL>
8000913a:	00b60963          	beq	a2,a1,8000914c <raise+0x52>
8000913e:	c28c                	sw	a1,0(a3)
80009140:	9602                	jalr	a2
80009142:	4581                	li	a1,0
80009144:	852e                	mv	a0,a1
80009146:	40b2                	lw	ra,12(sp)
80009148:	0141                	addi	sp,sp,16
8000914a:	8082                	ret
8000914c:	4505                	li	a0,1
8000914e:	f17f90ef          	jal	80003064 <exit>

Disassembly of section .text.libc.__SEGGER_RTL_puts_no_nl:

80009152 <__SEGGER_RTL_puts_no_nl>:
80009152:	1141                	addi	sp,sp,-16
80009154:	c606                	sw	ra,12(sp)
80009156:	c422                	sw	s0,8(sp)
80009158:	c226                	sw	s1,4(sp)
8000915a:	012005b7          	lui	a1,0x1200
8000915e:	0485a403          	lw	s0,72(a1) # 1200048 <stdout>
80009162:	84aa                	mv	s1,a0
80009164:	35f000ef          	jal	80009cc2 <strlen>
80009168:	862a                	mv	a2,a0
8000916a:	8522                	mv	a0,s0
8000916c:	85a6                	mv	a1,s1
8000916e:	40b2                	lw	ra,12(sp)
80009170:	4422                	lw	s0,8(sp)
80009172:	4492                	lw	s1,4(sp)
80009174:	0141                	addi	sp,sp,16
80009176:	b515                	j	80008f9a <__SEGGER_RTL_X_file_write>

Disassembly of section .text.libc.fwrite:

80009178 <fwrite>:
80009178:	1101                	addi	sp,sp,-32
8000917a:	ce06                	sw	ra,28(sp)
8000917c:	cc22                	sw	s0,24(sp)
8000917e:	ca26                	sw	s1,20(sp)
80009180:	c84a                	sw	s2,16(sp)
80009182:	c64e                	sw	s3,12(sp)
80009184:	84b6                	mv	s1,a3
80009186:	89b2                	mv	s3,a2
80009188:	842e                	mv	s0,a1
8000918a:	892a                	mv	s2,a0
8000918c:	8536                	mv	a0,a3
8000918e:	3571                	jal	8000901a <__SEGGER_RTL_X_file_stat>
80009190:	00054663          	bltz	a0,8000919c <fwrite+0x24>
80009194:	02898633          	mul	a2,s3,s0
80009198:	00867463          	bgeu	a2,s0,800091a0 <fwrite+0x28>
8000919c:	4501                	li	a0,0
8000919e:	a031                	j	800091aa <fwrite+0x32>
800091a0:	8526                	mv	a0,s1
800091a2:	85ca                	mv	a1,s2
800091a4:	3bdd                	jal	80008f9a <__SEGGER_RTL_X_file_write>
800091a6:	02855533          	divu	a0,a0,s0
800091aa:	40f2                	lw	ra,28(sp)
800091ac:	4462                	lw	s0,24(sp)
800091ae:	44d2                	lw	s1,20(sp)
800091b0:	4942                	lw	s2,16(sp)
800091b2:	49b2                	lw	s3,12(sp)
800091b4:	6105                	addi	sp,sp,32
800091b6:	8082                	ret

Disassembly of section .text.libc.setvbuf:

800091b8 <setvbuf>:
800091b8:	4501                	li	a0,0
800091ba:	8082                	ret

Disassembly of section .text.libc.__fixunssfdi:

800091bc <__fixunssfdi>:
800091bc:	e0050553          	fmv.x.w	a0,fa0
800091c0:	04054a63          	bltz	a0,80009214 <.L__fixunssfdi_zero_result>
800091c4:	00151613          	slli	a2,a0,0x1
800091c8:	8261                	srli	a2,a2,0x18
800091ca:	f8160613          	addi	a2,a2,-127 # 11fff81 <_flash_size+0x1fff81>
800091ce:	04064363          	bltz	a2,80009214 <.L__fixunssfdi_zero_result>
800091d2:	800006b7          	lui	a3,0x80000
800091d6:	02000293          	li	t0,32
800091da:	00565b63          	bge	a2,t0,800091f0 <.L__fixunssfdi_long_shift>
800091de:	40c00633          	neg	a2,a2
800091e2:	067d                	addi	a2,a2,31
800091e4:	0522                	slli	a0,a0,0x8
800091e6:	8d55                	or	a0,a0,a3
800091e8:	00c55533          	srl	a0,a0,a2
800091ec:	4581                	li	a1,0
800091ee:	8082                	ret

800091f0 <.L__fixunssfdi_long_shift>:
800091f0:	40c00633          	neg	a2,a2
800091f4:	03f60613          	addi	a2,a2,63
800091f8:	02064163          	bltz	a2,8000921a <.L__fixunssfdi_overflow_result>
800091fc:	00851593          	slli	a1,a0,0x8
80009200:	8dd5                	or	a1,a1,a3
80009202:	4501                	li	a0,0
80009204:	c619                	beqz	a2,80009212 <.L__fixunssfdi_shift_32>
80009206:	40c006b3          	neg	a3,a2
8000920a:	00d59533          	sll	a0,a1,a3
8000920e:	00c5d5b3          	srl	a1,a1,a2

80009212 <.L__fixunssfdi_shift_32>:
80009212:	8082                	ret

80009214 <.L__fixunssfdi_zero_result>:
80009214:	4501                	li	a0,0
80009216:	4581                	li	a1,0
80009218:	8082                	ret

8000921a <.L__fixunssfdi_overflow_result>:
8000921a:	557d                	li	a0,-1
8000921c:	55fd                	li	a1,-1
8000921e:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ldouble_to_double:

80009220 <__SEGGER_RTL_ldouble_to_double>:
80009220:	00169793          	slli	a5,a3,0x1
80009224:	453d                	li	a0,15
80009226:	83c5                	srli	a5,a5,0x11
80009228:	052a                	slli	a0,a0,0xa
8000922a:	80000837          	lui	a6,0x80000
8000922e:	00f56663          	bltu	a0,a5,8000923a <__SEGGER_RTL_ldouble_to_double+0x1a>
80009232:	4501                	li	a0,0
80009234:	0106f5b3          	and	a1,a3,a6
80009238:	8082                	ret
8000923a:	5545                	li	a0,-15
8000923c:	6711                	lui	a4,0x4
8000923e:	052a                	slli	a0,a0,0xa
80009240:	953e                	add	a0,a0,a5
80009242:	3ff70713          	addi	a4,a4,1023 # 43ff <__HEAPSIZE__+0x3ff>
80009246:	83a9                	srli	a5,a5,0xa
80009248:	00e50963          	beq	a0,a4,8000925a <__SEGGER_RTL_ldouble_to_double+0x3a>
8000924c:	0117b713          	sltiu	a4,a5,17
80009250:	40e00733          	neg	a4,a4
80009254:	8ef9                	and	a3,a3,a4
80009256:	8e79                	and	a2,a2,a4
80009258:	8df9                	and	a1,a1,a4
8000925a:	4741                	li	a4,16
8000925c:	00f77463          	bgeu	a4,a5,80009264 <__SEGGER_RTL_ldouble_to_double+0x44>
80009260:	7ff00513          	li	a0,2047
80009264:	0106f733          	and	a4,a3,a6
80009268:	0552                	slli	a0,a0,0x14
8000926a:	8d59                	or	a0,a0,a4
8000926c:	01c65713          	srli	a4,a2,0x1c
80009270:	0692                	slli	a3,a3,0x4
80009272:	0612                	slli	a2,a2,0x4
80009274:	01c5d793          	srli	a5,a1,0x1c
80009278:	8ed9                	or	a3,a3,a4
8000927a:	06b2                	slli	a3,a3,0xc
8000927c:	00c6d593          	srli	a1,a3,0xc
80009280:	8dc9                	or	a1,a1,a0
80009282:	00f66533          	or	a0,a2,a5
80009286:	8082                	ret

Disassembly of section .text.libc.__trunctfsf2:

80009288 <__trunctfsf2>:
80009288:	1141                	addi	sp,sp,-16
8000928a:	c606                	sw	ra,12(sp)
8000928c:	4118                	lw	a4,0(a0)
8000928e:	414c                	lw	a1,4(a0)
80009290:	4510                	lw	a2,8(a0)
80009292:	4554                	lw	a3,12(a0)
80009294:	853a                	mv	a0,a4
80009296:	3769                	jal	80009220 <__SEGGER_RTL_ldouble_to_double>
80009298:	fcafc0ef          	jal	80005a62 <__truncdfsf2>
8000929c:	40b2                	lw	ra,12(sp)
8000929e:	0141                	addi	sp,sp,16
800092a0:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_signbit:

800092a2 <__SEGGER_RTL_float32_signbit>:
800092a2:	e0050553          	fmv.x.w	a0,fa0
800092a6:	817d                	srli	a0,a0,0x1f
800092a8:	8082                	ret

Disassembly of section .text.libc.ldexpf:

800092aa <ldexpf>:
800092aa:	e00505d3          	fmv.x.w	a1,fa0
800092ae:	00159613          	slli	a2,a1,0x1
800092b2:	8261                	srli	a2,a2,0x18
800092b4:	f0160693          	addi	a3,a2,-255
800092b8:	f0200713          	li	a4,-254
800092bc:	02e6ec63          	bltu	a3,a4,800092f4 <ldexpf+0x4a>
800092c0:	9532                	add	a0,a0,a2
800092c2:	fff50613          	addi	a2,a0,-1 # f03fffff <__AHB_SRAM_segment_end__+0x1f7fff>
800092c6:	0fd00693          	li	a3,253
800092ca:	00c6e963          	bltu	a3,a2,800092dc <ldexpf+0x32>
800092ce:	80800637          	lui	a2,0x80800
800092d2:	167d                	addi	a2,a2,-1 # 807fffff <__FLASH_segment_used_end__+0x7f59c3>
800092d4:	8df1                	and	a1,a1,a2
800092d6:	055e                	slli	a0,a0,0x17
800092d8:	8d4d                	or	a0,a0,a1
800092da:	a819                	j	800092f0 <ldexpf+0x46>
800092dc:	00152513          	slti	a0,a0,1
800092e0:	80000637          	lui	a2,0x80000
800092e4:	8df1                	and	a1,a1,a2
800092e6:	157d                	addi	a0,a0,-1
800092e8:	7f800637          	lui	a2,0x7f800
800092ec:	8d71                	and	a0,a0,a2
800092ee:	8d4d                	or	a0,a0,a1
800092f0:	f0050553          	fmv.w.x	fa0,a0
800092f4:	8082                	ret

Disassembly of section .text.libc.floorf:

800092f6 <floorf>:
800092f6:	e0050553          	fmv.x.w	a0,fa0
800092fa:	e00515d3          	fclass.s	a1,fa0
800092fe:	00151613          	slli	a2,a0,0x1
80009302:	3bd5f693          	andi	a3,a1,957
80009306:	01865593          	srli	a1,a2,0x18
8000930a:	eea9                	bnez	a3,80009364 <floorf+0x6e>
8000930c:	07e00613          	li	a2,126
80009310:	00b66763          	bltu	a2,a1,8000931e <floorf+0x28>
80009314:	04055563          	bgez	a0,8000935e <floorf+0x68>
80009318:	bf800537          	lui	a0,0xbf800
8000931c:	a835                	j	80009358 <floorf+0x62>
8000931e:	09500613          	li	a2,149
80009322:	02b66d63          	bltu	a2,a1,8000935c <floorf+0x66>
80009326:	f8158593          	addi	a1,a1,-127
8000932a:	ff800637          	lui	a2,0xff800
8000932e:	00052693          	slti	a3,a0,0
80009332:	40b65633          	sra	a2,a2,a1
80009336:	8e69                	and	a2,a2,a0
80009338:	00b51533          	sll	a0,a0,a1
8000933c:	0016c693          	xori	a3,a3,1
80009340:	0526                	slli	a0,a0,0x9
80009342:	8125                	srli	a0,a0,0x9
80009344:	00153513          	seqz	a0,a0
80009348:	8d55                	or	a0,a0,a3
8000934a:	008006b7          	lui	a3,0x800
8000934e:	00b6d5b3          	srl	a1,a3,a1
80009352:	157d                	addi	a0,a0,-1 # bf7fffff <__FLASH_segment_end__+0x3e7fffff>
80009354:	8d6d                	and	a0,a0,a1
80009356:	9532                	add	a0,a0,a2
80009358:	f0050553          	fmv.w.x	fa0,a0
8000935c:	8082                	ret
8000935e:	f0000553          	fmv.w.x	fa0,zero
80009362:	8082                	ret
80009364:	f9f5                	bnez	a1,80009358 <floorf+0x62>
80009366:	800005b7          	lui	a1,0x80000
8000936a:	8d6d                	and	a0,a0,a1
8000936c:	b7f5                	j	80009358 <floorf+0x62>

Disassembly of section .text.libc.__udivdi3:

8000936e <__udivdi3>:
8000936e:	872e                	mv	a4,a1
80009370:	e2b1                	bnez	a3,800093b4 <__udivdi3+0x46>
80009372:	2a070863          	beqz	a4,80009622 <__udivdi3+0x2b4>
80009376:	01865793          	srli	a5,a2,0x18
8000937a:	8fd5                	or	a5,a5,a3
8000937c:	ef85                	bnez	a5,800093b4 <__udivdi3+0x46>
8000937e:	00563813          	sltiu	a6,a2,5
80009382:	0016b793          	seqz	a5,a3
80009386:	0107f7b3          	and	a5,a5,a6
8000938a:	3c078363          	beqz	a5,80009750 <__udivdi3+0x3e2>
8000938e:	4689                	li	a3,2
80009390:	3ec6ce63          	blt	a3,a2,8000978c <__udivdi3+0x41e>
80009394:	4785                	li	a5,1
80009396:	86aa                	mv	a3,a0
80009398:	28f60f63          	beq	a2,a5,80009636 <__udivdi3+0x2c8>
8000939c:	4681                	li	a3,0
8000939e:	4789                	li	a5,2
800093a0:	4701                	li	a4,0
800093a2:	28f61a63          	bne	a2,a5,80009636 <__udivdi3+0x2c8>
800093a6:	8105                	srli	a0,a0,0x1
800093a8:	01f59693          	slli	a3,a1,0x1f
800093ac:	8ec9                	or	a3,a3,a0
800093ae:	0015d713          	srli	a4,a1,0x1
800093b2:	a451                	j	80009636 <__udivdi3+0x2c8>
800093b4:	14068e63          	beqz	a3,80009510 <__udivdi3+0x1a2>
800093b8:	0106d813          	srli	a6,a3,0x10
800093bc:	00155293          	srli	t0,a0,0x1
800093c0:	01f59713          	slli	a4,a1,0x1f
800093c4:	0015d893          	srli	a7,a1,0x1
800093c8:	00165313          	srli	t1,a2,0x1
800093cc:	8000a3b7          	lui	t2,0x8000a
800093d0:	85a38393          	addi	t2,t2,-1958 # 8000985a <__SEGGER_RTL_Moeller_inverse_lut>
800093d4:	00183793          	seqz	a5,a6
800093d8:	00e2e2b3          	or	t0,t0,a4
800093dc:	00479813          	slli	a6,a5,0x4
800093e0:	010697b3          	sll	a5,a3,a6
800093e4:	0187d713          	srli	a4,a5,0x18
800093e8:	00173713          	seqz	a4,a4
800093ec:	070e                	slli	a4,a4,0x3
800093ee:	00e79e33          	sll	t3,a5,a4
800093f2:	00e86833          	or	a6,a6,a4
800093f6:	01ce5793          	srli	a5,t3,0x1c
800093fa:	0017b793          	seqz	a5,a5
800093fe:	078a                	slli	a5,a5,0x2
80009400:	00fe1e33          	sll	t3,t3,a5
80009404:	00f86833          	or	a6,a6,a5
80009408:	01ee5713          	srli	a4,t3,0x1e
8000940c:	00173713          	seqz	a4,a4
80009410:	0706                	slli	a4,a4,0x1
80009412:	00ee17b3          	sll	a5,t3,a4
80009416:	00e86733          	or	a4,a6,a4
8000941a:	fff7c793          	not	a5,a5
8000941e:	83fd                	srli	a5,a5,0x1f
80009420:	8f5d                	or	a4,a4,a5
80009422:	00e697b3          	sll	a5,a3,a4
80009426:	01f74813          	xori	a6,a4,31
8000942a:	01035733          	srl	a4,t1,a6
8000942e:	00e7efb3          	or	t6,a5,a4
80009432:	001ff313          	andi	t1,t6,1
80009436:	016fd713          	srli	a4,t6,0x16
8000943a:	0706                	slli	a4,a4,0x1
8000943c:	971e                	add	a4,a4,t2
8000943e:	c0075383          	lhu	t2,-1024(a4)
80009442:	00bfd713          	srli	a4,t6,0xb
80009446:	001fde13          	srli	t3,t6,0x1
8000944a:	00170e93          	addi	t4,a4,1
8000944e:	02738733          	mul	a4,t2,t2
80009452:	03d73eb3          	mulhu	t4,a4,t4
80009456:	8f7e                	mv	t5,t6
80009458:	9e1a                	add	t3,t3,t1
8000945a:	40600333          	neg	t1,t1
8000945e:	0392                	slli	t2,t2,0x4
80009460:	fffec713          	not	a4,t4
80009464:	93ba                	add	t2,t2,a4
80009466:	0013d713          	srli	a4,t2,0x1
8000946a:	00e37333          	and	t1,t1,a4
8000946e:	87fe                	mv	a5,t6
80009470:	03c38733          	mul	a4,t2,t3
80009474:	40e30733          	sub	a4,t1,a4
80009478:	00f39313          	slli	t1,t2,0xf
8000947c:	02e3b733          	mulhu	a4,t2,a4
80009480:	8305                	srli	a4,a4,0x1
80009482:	00e30e33          	add	t3,t1,a4
80009486:	03fe0333          	mul	t1,t3,t6
8000948a:	03fe33b3          	mulhu	t2,t3,t6
8000948e:	9f1a                	add	t5,t5,t1
80009490:	006f3733          	sltu	a4,t5,t1
80009494:	97ba                	add	a5,a5,a4
80009496:	979e                	add	a5,a5,t2
80009498:	40fe0733          	sub	a4,t3,a5
8000949c:	03173333          	mulhu	t1,a4,a7
800094a0:	03170733          	mul	a4,a4,a7
800094a4:	00e283b3          	add	t2,t0,a4
800094a8:	0053b7b3          	sltu	a5,t2,t0
800094ac:	989a                	add	a7,a7,t1
800094ae:	00f88333          	add	t1,a7,a5
800094b2:	00130893          	addi	a7,t1,1
800094b6:	03f887b3          	mul	a5,a7,t6
800094ba:	40f287b3          	sub	a5,t0,a5
800094be:	00f3b733          	sltu	a4,t2,a5
800094c2:	40e00733          	neg	a4,a4
800094c6:	01f772b3          	and	t0,a4,t6
800094ca:	92be                	add	t0,t0,a5
800094cc:	00f3e363          	bltu	t2,a5,800094d2 <__udivdi3+0x164>
800094d0:	8346                	mv	t1,a7
800094d2:	01f2b733          	sltu	a4,t0,t6
800094d6:	00174713          	xori	a4,a4,1
800094da:	971a                	add	a4,a4,t1
800094dc:	01075733          	srl	a4,a4,a6
800094e0:	fff70793          	addi	a5,a4,-1
800094e4:	00f73733          	sltu	a4,a4,a5
800094e8:	177d                	addi	a4,a4,-1
800094ea:	8ff9                	and	a5,a5,a4
800094ec:	02f68833          	mul	a6,a3,a5
800094f0:	02f638b3          	mulhu	a7,a2,a5
800094f4:	02f60733          	mul	a4,a2,a5
800094f8:	9846                	add	a6,a6,a7
800094fa:	41058833          	sub	a6,a1,a6
800094fe:	00e535b3          	sltu	a1,a0,a4
80009502:	40b805b3          	sub	a1,a6,a1
80009506:	12d58163          	beq	a1,a3,80009628 <__udivdi3+0x2ba>
8000950a:	00d5b533          	sltu	a0,a1,a3
8000950e:	a205                	j	8000962e <__udivdi3+0x2c0>
80009510:	10070963          	beqz	a4,80009622 <__udivdi3+0x2b4>
80009514:	12c77463          	bgeu	a4,a2,8000963c <__udivdi3+0x2ce>
80009518:	01065693          	srli	a3,a2,0x10
8000951c:	00155893          	srli	a7,a0,0x1
80009520:	8000a837          	lui	a6,0x8000a
80009524:	85a80813          	addi	a6,a6,-1958 # 8000985a <__SEGGER_RTL_Moeller_inverse_lut>
80009528:	0016b693          	seqz	a3,a3
8000952c:	0692                	slli	a3,a3,0x4
8000952e:	00d61733          	sll	a4,a2,a3
80009532:	01875793          	srli	a5,a4,0x18
80009536:	0017b793          	seqz	a5,a5
8000953a:	078e                	slli	a5,a5,0x3
8000953c:	00f71733          	sll	a4,a4,a5
80009540:	8edd                	or	a3,a3,a5
80009542:	01c75793          	srli	a5,a4,0x1c
80009546:	0017b793          	seqz	a5,a5
8000954a:	078a                	slli	a5,a5,0x2
8000954c:	00f71733          	sll	a4,a4,a5
80009550:	8edd                	or	a3,a3,a5
80009552:	01e75793          	srli	a5,a4,0x1e
80009556:	0017b793          	seqz	a5,a5
8000955a:	0786                	slli	a5,a5,0x1
8000955c:	00f71733          	sll	a4,a4,a5
80009560:	8edd                	or	a3,a3,a5
80009562:	fff74713          	not	a4,a4
80009566:	837d                	srli	a4,a4,0x1f
80009568:	8ed9                	or	a3,a3,a4
8000956a:	00d59733          	sll	a4,a1,a3
8000956e:	01f6c793          	xori	a5,a3,31
80009572:	00d512b3          	sll	t0,a0,a3
80009576:	00d616b3          	sll	a3,a2,a3
8000957a:	00f8d633          	srl	a2,a7,a5
8000957e:	0016f593          	andi	a1,a3,1
80009582:	00b6d793          	srli	a5,a3,0xb
80009586:	0166d513          	srli	a0,a3,0x16
8000958a:	0506                	slli	a0,a0,0x1
8000958c:	9542                	add	a0,a0,a6
8000958e:	c0055503          	lhu	a0,-1024(a0)
80009592:	0016d813          	srli	a6,a3,0x1
80009596:	00c768b3          	or	a7,a4,a2
8000959a:	0785                	addi	a5,a5,1
8000959c:	02a50733          	mul	a4,a0,a0
800095a0:	02f73733          	mulhu	a4,a4,a5
800095a4:	87b6                	mv	a5,a3
800095a6:	982e                	add	a6,a6,a1
800095a8:	40b005b3          	neg	a1,a1
800095ac:	0512                	slli	a0,a0,0x4
800095ae:	fff74713          	not	a4,a4
800095b2:	953a                	add	a0,a0,a4
800095b4:	00155713          	srli	a4,a0,0x1
800095b8:	8df9                	and	a1,a1,a4
800095ba:	8736                	mv	a4,a3
800095bc:	03050633          	mul	a2,a0,a6
800095c0:	8d91                	sub	a1,a1,a2
800095c2:	00f51613          	slli	a2,a0,0xf
800095c6:	02b53533          	mulhu	a0,a0,a1
800095ca:	8105                	srli	a0,a0,0x1
800095cc:	9532                	add	a0,a0,a2
800095ce:	02d505b3          	mul	a1,a0,a3
800095d2:	02d53633          	mulhu	a2,a0,a3
800095d6:	97ae                	add	a5,a5,a1
800095d8:	00b7b5b3          	sltu	a1,a5,a1
800095dc:	972e                	add	a4,a4,a1
800095de:	9732                	add	a4,a4,a2
800095e0:	8d19                	sub	a0,a0,a4
800095e2:	031535b3          	mulhu	a1,a0,a7
800095e6:	03150533          	mul	a0,a0,a7
800095ea:	00a28733          	add	a4,t0,a0
800095ee:	00573533          	sltu	a0,a4,t0
800095f2:	95c6                	add	a1,a1,a7
800095f4:	952e                	add	a0,a0,a1
800095f6:	00150613          	addi	a2,a0,1
800095fa:	02d605b3          	mul	a1,a2,a3
800095fe:	40b287b3          	sub	a5,t0,a1
80009602:	00f735b3          	sltu	a1,a4,a5
80009606:	40b005b3          	neg	a1,a1
8000960a:	8df5                	and	a1,a1,a3
8000960c:	95be                	add	a1,a1,a5
8000960e:	00f76363          	bltu	a4,a5,80009614 <__udivdi3+0x2a6>
80009612:	8532                	mv	a0,a2
80009614:	4701                	li	a4,0
80009616:	00d5b5b3          	sltu	a1,a1,a3
8000961a:	0015c693          	xori	a3,a1,1
8000961e:	96aa                	add	a3,a3,a0
80009620:	a819                	j	80009636 <__udivdi3+0x2c8>
80009622:	02c556b3          	divu	a3,a0,a2
80009626:	a801                	j	80009636 <__udivdi3+0x2c8>
80009628:	8d19                	sub	a0,a0,a4
8000962a:	00c53533          	sltu	a0,a0,a2
8000962e:	4701                	li	a4,0
80009630:	00154693          	xori	a3,a0,1
80009634:	96be                	add	a3,a3,a5
80009636:	8536                	mv	a0,a3
80009638:	85ba                	mv	a1,a4
8000963a:	8082                	ret
8000963c:	02c758b3          	divu	a7,a4,a2
80009640:	01065693          	srli	a3,a2,0x10
80009644:	00155293          	srli	t0,a0,0x1
80009648:	8000a837          	lui	a6,0x8000a
8000964c:	85a80813          	addi	a6,a6,-1958 # 8000985a <__SEGGER_RTL_Moeller_inverse_lut>
80009650:	0016b693          	seqz	a3,a3
80009654:	02c885b3          	mul	a1,a7,a2
80009658:	0692                	slli	a3,a3,0x4
8000965a:	8f0d                	sub	a4,a4,a1
8000965c:	00d617b3          	sll	a5,a2,a3
80009660:	0187d593          	srli	a1,a5,0x18
80009664:	0015b593          	seqz	a1,a1
80009668:	058e                	slli	a1,a1,0x3
8000966a:	00b797b3          	sll	a5,a5,a1
8000966e:	8dd5                	or	a1,a1,a3
80009670:	01c7d693          	srli	a3,a5,0x1c
80009674:	0016b693          	seqz	a3,a3
80009678:	068a                	slli	a3,a3,0x2
8000967a:	00d797b3          	sll	a5,a5,a3
8000967e:	8dd5                	or	a1,a1,a3
80009680:	01e7d693          	srli	a3,a5,0x1e
80009684:	0016b693          	seqz	a3,a3
80009688:	0686                	slli	a3,a3,0x1
8000968a:	00d797b3          	sll	a5,a5,a3
8000968e:	8dd5                	or	a1,a1,a3
80009690:	fff7c693          	not	a3,a5
80009694:	82fd                	srli	a3,a3,0x1f
80009696:	8dd5                	or	a1,a1,a3
80009698:	00b71733          	sll	a4,a4,a1
8000969c:	01f5c793          	xori	a5,a1,31
800096a0:	00b51333          	sll	t1,a0,a1
800096a4:	00b61633          	sll	a2,a2,a1
800096a8:	00f2d5b3          	srl	a1,t0,a5
800096ac:	00167693          	andi	a3,a2,1
800096b0:	00b65793          	srli	a5,a2,0xb
800096b4:	01665513          	srli	a0,a2,0x16
800096b8:	0506                	slli	a0,a0,0x1
800096ba:	9542                	add	a0,a0,a6
800096bc:	c0055503          	lhu	a0,-1024(a0)
800096c0:	00165813          	srli	a6,a2,0x1
800096c4:	00b762b3          	or	t0,a4,a1
800096c8:	0785                	addi	a5,a5,1
800096ca:	02a50733          	mul	a4,a0,a0
800096ce:	02f73733          	mulhu	a4,a4,a5
800096d2:	87b2                	mv	a5,a2
800096d4:	9836                	add	a6,a6,a3
800096d6:	40d006b3          	neg	a3,a3
800096da:	0512                	slli	a0,a0,0x4
800096dc:	fff74713          	not	a4,a4
800096e0:	953a                	add	a0,a0,a4
800096e2:	00155713          	srli	a4,a0,0x1
800096e6:	8ef9                	and	a3,a3,a4
800096e8:	8732                	mv	a4,a2
800096ea:	030505b3          	mul	a1,a0,a6
800096ee:	8e8d                	sub	a3,a3,a1
800096f0:	00f51593          	slli	a1,a0,0xf
800096f4:	02d53533          	mulhu	a0,a0,a3
800096f8:	8105                	srli	a0,a0,0x1
800096fa:	952e                	add	a0,a0,a1
800096fc:	02c505b3          	mul	a1,a0,a2
80009700:	02c536b3          	mulhu	a3,a0,a2
80009704:	97ae                	add	a5,a5,a1
80009706:	00b7b5b3          	sltu	a1,a5,a1
8000970a:	972e                	add	a4,a4,a1
8000970c:	9736                	add	a4,a4,a3
8000970e:	8d19                	sub	a0,a0,a4
80009710:	025535b3          	mulhu	a1,a0,t0
80009714:	02550533          	mul	a0,a0,t0
80009718:	00a307b3          	add	a5,t1,a0
8000971c:	0067b533          	sltu	a0,a5,t1
80009720:	9596                	add	a1,a1,t0
80009722:	952e                	add	a0,a0,a1
80009724:	00150713          	addi	a4,a0,1
80009728:	02c705b3          	mul	a1,a4,a2
8000972c:	40b305b3          	sub	a1,t1,a1
80009730:	00b7b6b3          	sltu	a3,a5,a1
80009734:	40d006b3          	neg	a3,a3
80009738:	8ef1                	and	a3,a3,a2
8000973a:	96ae                	add	a3,a3,a1
8000973c:	00b7e363          	bltu	a5,a1,80009742 <__udivdi3+0x3d4>
80009740:	853a                	mv	a0,a4
80009742:	00c6b5b3          	sltu	a1,a3,a2
80009746:	0015c693          	xori	a3,a1,1
8000974a:	96aa                	add	a3,a3,a0
8000974c:	8746                	mv	a4,a7
8000974e:	b5e5                	j	80009636 <__udivdi3+0x2c8>
80009750:	01065793          	srli	a5,a2,0x10
80009754:	02c5d733          	divu	a4,a1,a2
80009758:	8edd                	or	a3,a3,a5
8000975a:	02c707b3          	mul	a5,a4,a2
8000975e:	8d9d                	sub	a1,a1,a5
80009760:	e6a9                	bnez	a3,800097aa <__udivdi3+0x43c>
80009762:	01055693          	srli	a3,a0,0x10
80009766:	05c2                	slli	a1,a1,0x10
80009768:	0542                	slli	a0,a0,0x10
8000976a:	8dd5                	or	a1,a1,a3
8000976c:	8141                	srli	a0,a0,0x10
8000976e:	02c5d5b3          	divu	a1,a1,a2
80009772:	02c587b3          	mul	a5,a1,a2
80009776:	8e9d                	sub	a3,a3,a5
80009778:	06c2                	slli	a3,a3,0x10
8000977a:	8d55                	or	a0,a0,a3
8000977c:	02c556b3          	divu	a3,a0,a2
80009780:	05c2                	slli	a1,a1,0x10
80009782:	96ae                	add	a3,a3,a1
80009784:	00b6b533          	sltu	a0,a3,a1
80009788:	972a                	add	a4,a4,a0
8000978a:	b575                	j	80009636 <__udivdi3+0x2c8>
8000978c:	468d                	li	a3,3
8000978e:	06d60d63          	beq	a2,a3,80009808 <__udivdi3+0x49a>
80009792:	4681                	li	a3,0
80009794:	4791                	li	a5,4
80009796:	4701                	li	a4,0
80009798:	e8f61fe3          	bne	a2,a5,80009636 <__udivdi3+0x2c8>
8000979c:	8109                	srli	a0,a0,0x2
8000979e:	01e59693          	slli	a3,a1,0x1e
800097a2:	8ec9                	or	a3,a3,a0
800097a4:	0025d713          	srli	a4,a1,0x2
800097a8:	b579                	j	80009636 <__udivdi3+0x2c8>
800097aa:	01855813          	srli	a6,a0,0x18
800097ae:	05a2                	slli	a1,a1,0x8
800097b0:	00851793          	slli	a5,a0,0x8
800097b4:	01051693          	slli	a3,a0,0x10
800097b8:	0ff57893          	zext.b	a7,a0
800097bc:	0105e5b3          	or	a1,a1,a6
800097c0:	83e1                	srli	a5,a5,0x18
800097c2:	0186d813          	srli	a6,a3,0x18
800097c6:	02c5d533          	divu	a0,a1,a2
800097ca:	02c506b3          	mul	a3,a0,a2
800097ce:	0562                	slli	a0,a0,0x18
800097d0:	8d95                	sub	a1,a1,a3
800097d2:	05a2                	slli	a1,a1,0x8
800097d4:	8ddd                	or	a1,a1,a5
800097d6:	02c5d6b3          	divu	a3,a1,a2
800097da:	02c687b3          	mul	a5,a3,a2
800097de:	06c2                	slli	a3,a3,0x10
800097e0:	8d9d                	sub	a1,a1,a5
800097e2:	9536                	add	a0,a0,a3
800097e4:	05a2                	slli	a1,a1,0x8
800097e6:	0105e5b3          	or	a1,a1,a6
800097ea:	02c5d6b3          	divu	a3,a1,a2
800097ee:	02c687b3          	mul	a5,a3,a2
800097f2:	06a2                	slli	a3,a3,0x8
800097f4:	8d9d                	sub	a1,a1,a5
800097f6:	05a2                	slli	a1,a1,0x8
800097f8:	0115e5b3          	or	a1,a1,a7
800097fc:	02c5d5b3          	divu	a1,a1,a2
80009800:	9536                	add	a0,a0,a3
80009802:	00b506b3          	add	a3,a0,a1
80009806:	bd05                	j	80009636 <__udivdi3+0x2c8>
80009808:	555555b7          	lui	a1,0x55555
8000980c:	55558593          	addi	a1,a1,1365 # 55555555 <_extram_size+0x53555555>
80009810:	02a5b633          	mulhu	a2,a1,a0
80009814:	02a58533          	mul	a0,a1,a0
80009818:	02e5b6b3          	mulhu	a3,a1,a4
8000981c:	02e585b3          	mul	a1,a1,a4
80009820:	962e                	add	a2,a2,a1
80009822:	00b635b3          	sltu	a1,a2,a1
80009826:	9532                	add	a0,a0,a2
80009828:	95b6                	add	a1,a1,a3
8000982a:	00c536b3          	sltu	a3,a0,a2
8000982e:	96ae                	add	a3,a3,a1
80009830:	00d60733          	add	a4,a2,a3
80009834:	9536                	add	a0,a0,a3
80009836:	00c73633          	sltu	a2,a4,a2
8000983a:	00d536b3          	sltu	a3,a0,a3
8000983e:	0505                	addi	a0,a0,1
80009840:	95b2                	add	a1,a1,a2
80009842:	00d70633          	add	a2,a4,a3
80009846:	00153693          	seqz	a3,a0
8000984a:	00e63533          	sltu	a0,a2,a4
8000984e:	96b2                	add	a3,a3,a2
80009850:	952e                	add	a0,a0,a1
80009852:	00c6b733          	sltu	a4,a3,a2
80009856:	972a                	add	a4,a4,a0
80009858:	bbf9                	j	80009636 <__udivdi3+0x2c8>

Disassembly of section .text.libc.memset:

80009c5a <memset>:
80009c5a:	872a                	mv	a4,a0
80009c5c:	c22d                	beqz	a2,80009cbe <.Lmemset_memset_end>

80009c5e <.Lmemset_unaligned_byte_set_loop>:
80009c5e:	01e51693          	slli	a3,a0,0x1e
80009c62:	c699                	beqz	a3,80009c70 <.Lmemset_fast_set>
80009c64:	00b50023          	sb	a1,0(a0)
80009c68:	0505                	addi	a0,a0,1
80009c6a:	167d                	addi	a2,a2,-1 # ff7fffff <__AHB_SRAM_segment_end__+0xf5f7fff>
80009c6c:	fa6d                	bnez	a2,80009c5e <.Lmemset_unaligned_byte_set_loop>
80009c6e:	a881                	j	80009cbe <.Lmemset_memset_end>

80009c70 <.Lmemset_fast_set>:
80009c70:	0ff5f593          	zext.b	a1,a1
80009c74:	00859693          	slli	a3,a1,0x8
80009c78:	8dd5                	or	a1,a1,a3
80009c7a:	01059693          	slli	a3,a1,0x10
80009c7e:	8dd5                	or	a1,a1,a3
80009c80:	02000693          	li	a3,32
80009c84:	00d66f63          	bltu	a2,a3,80009ca2 <.Lmemset_word_set>

80009c88 <.Lmemset_fast_set_loop>:
80009c88:	c10c                	sw	a1,0(a0)
80009c8a:	c14c                	sw	a1,4(a0)
80009c8c:	c50c                	sw	a1,8(a0)
80009c8e:	c54c                	sw	a1,12(a0)
80009c90:	c90c                	sw	a1,16(a0)
80009c92:	c94c                	sw	a1,20(a0)
80009c94:	cd0c                	sw	a1,24(a0)
80009c96:	cd4c                	sw	a1,28(a0)
80009c98:	9536                	add	a0,a0,a3
80009c9a:	8e15                	sub	a2,a2,a3
80009c9c:	fed676e3          	bgeu	a2,a3,80009c88 <.Lmemset_fast_set_loop>
80009ca0:	ce19                	beqz	a2,80009cbe <.Lmemset_memset_end>

80009ca2 <.Lmemset_word_set>:
80009ca2:	4691                	li	a3,4
80009ca4:	00d66863          	bltu	a2,a3,80009cb4 <.Lmemset_byte_set_loop>

80009ca8 <.Lmemset_word_set_loop>:
80009ca8:	c10c                	sw	a1,0(a0)
80009caa:	9536                	add	a0,a0,a3
80009cac:	8e15                	sub	a2,a2,a3
80009cae:	fed67de3          	bgeu	a2,a3,80009ca8 <.Lmemset_word_set_loop>
80009cb2:	c611                	beqz	a2,80009cbe <.Lmemset_memset_end>

80009cb4 <.Lmemset_byte_set_loop>:
80009cb4:	00b50023          	sb	a1,0(a0)
80009cb8:	0505                	addi	a0,a0,1
80009cba:	167d                	addi	a2,a2,-1
80009cbc:	fe65                	bnez	a2,80009cb4 <.Lmemset_byte_set_loop>

80009cbe <.Lmemset_memset_end>:
80009cbe:	853a                	mv	a0,a4
80009cc0:	8082                	ret

Disassembly of section .text.libc.strlen:

80009cc2 <strlen>:
80009cc2:	85aa                	mv	a1,a0
80009cc4:	00357693          	andi	a3,a0,3
80009cc8:	c29d                	beqz	a3,80009cee <.Lstrlen_aligned>
80009cca:	00054603          	lbu	a2,0(a0)
80009cce:	ce21                	beqz	a2,80009d26 <.Lstrlen_done>
80009cd0:	0505                	addi	a0,a0,1
80009cd2:	00357693          	andi	a3,a0,3
80009cd6:	ce81                	beqz	a3,80009cee <.Lstrlen_aligned>
80009cd8:	00054603          	lbu	a2,0(a0)
80009cdc:	c629                	beqz	a2,80009d26 <.Lstrlen_done>
80009cde:	0505                	addi	a0,a0,1
80009ce0:	00357693          	andi	a3,a0,3
80009ce4:	c689                	beqz	a3,80009cee <.Lstrlen_aligned>
80009ce6:	00054603          	lbu	a2,0(a0)
80009cea:	ce15                	beqz	a2,80009d26 <.Lstrlen_done>
80009cec:	0505                	addi	a0,a0,1

80009cee <.Lstrlen_aligned>:
80009cee:	01010637          	lui	a2,0x1010
80009cf2:	10160613          	addi	a2,a2,257 # 1010101 <_flash_size+0x10101>
80009cf6:	00761693          	slli	a3,a2,0x7

80009cfa <.Lstrlen_wordstrlen>:
80009cfa:	4118                	lw	a4,0(a0)
80009cfc:	0511                	addi	a0,a0,4
80009cfe:	40c707b3          	sub	a5,a4,a2
80009d02:	fff74713          	not	a4,a4
80009d06:	8ff9                	and	a5,a5,a4
80009d08:	8ff5                	and	a5,a5,a3
80009d0a:	dbe5                	beqz	a5,80009cfa <.Lstrlen_wordstrlen>
80009d0c:	1571                	addi	a0,a0,-4
80009d0e:	01879713          	slli	a4,a5,0x18
80009d12:	eb11                	bnez	a4,80009d26 <.Lstrlen_done>
80009d14:	0505                	addi	a0,a0,1
80009d16:	01079713          	slli	a4,a5,0x10
80009d1a:	e711                	bnez	a4,80009d26 <.Lstrlen_done>
80009d1c:	0505                	addi	a0,a0,1
80009d1e:	00879713          	slli	a4,a5,0x8
80009d22:	e311                	bnez	a4,80009d26 <.Lstrlen_done>
80009d24:	0505                	addi	a0,a0,1

80009d26 <.Lstrlen_done>:
80009d26:	8d0d                	sub	a0,a0,a1
80009d28:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_current_locale:

80009d2a <__SEGGER_RTL_current_locale>:
80009d2a:	00000537          	lui	a0,0x0
80009d2e:	00450533          	add	a0,a0,tp
80009d32:	00052503          	lw	a0,0(a0) # 0 <__AHB_SRAM_segment_used_size__>
80009d36:	e519                	bnez	a0,80009d44 <__SEGGER_RTL_current_locale+0x1a>
80009d38:	00000537          	lui	a0,0x0
80009d3c:	00450533          	add	a0,a0,tp
80009d40:	00450513          	addi	a0,a0,4 # 4 <__AHB_SRAM_segment_used_size__+0x4>
80009d44:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_mbtowc:

80009d46 <__SEGGER_RTL_ascii_mbtowc>:
80009d46:	4701                	li	a4,0
80009d48:	c19d                	beqz	a1,80009d6e <__SEGGER_RTL_ascii_mbtowc+0x28>
80009d4a:	c215                	beqz	a2,80009d6e <__SEGGER_RTL_ascii_mbtowc+0x28>
80009d4c:	0005c603          	lbu	a2,0(a1)
80009d50:	01861593          	slli	a1,a2,0x18
80009d54:	0005cc63          	bltz	a1,80009d6c <__SEGGER_RTL_ascii_mbtowc+0x26>
80009d58:	85e1                	srai	a1,a1,0x18
80009d5a:	c111                	beqz	a0,80009d5e <__SEGGER_RTL_ascii_mbtowc+0x18>
80009d5c:	c110                	sw	a2,0(a0)
80009d5e:	0006a023          	sw	zero,0(a3) # 800000 <__DLM_segment_end__+0x5c0000>
80009d62:	0006a223          	sw	zero,4(a3)
80009d66:	00b03733          	snez	a4,a1
80009d6a:	a011                	j	80009d6e <__SEGGER_RTL_ascii_mbtowc+0x28>
80009d6c:	5779                	li	a4,-2
80009d6e:	853a                	mv	a0,a4
80009d70:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_wctomb:

80009d72 <__SEGGER_RTL_ascii_wctomb>:
80009d72:	07f00613          	li	a2,127
80009d76:	00b67463          	bgeu	a2,a1,80009d7e <__SEGGER_RTL_ascii_wctomb+0xc>
80009d7a:	5579                	li	a0,-2
80009d7c:	8082                	ret
80009d7e:	00b50023          	sb	a1,0(a0)
80009d82:	4505                	li	a0,1
80009d84:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_isctype:

80009d86 <__SEGGER_RTL_ascii_isctype>:
80009d86:	07f00613          	li	a2,127
80009d8a:	02a66263          	bltu	a2,a0,80009dae <__SEGGER_RTL_ascii_isctype+0x28>
80009d8e:	8000a637          	lui	a2,0x8000a
80009d92:	f4c60613          	addi	a2,a2,-180 # 80009f4c <__SEGGER_RTL_ascii_ctype_map>
80009d96:	9532                	add	a0,a0,a2
80009d98:	8000a637          	lui	a2,0x8000a
80009d9c:	f0260613          	addi	a2,a2,-254 # 80009f02 <__SEGGER_RTL_ascii_ctype_mask>
80009da0:	95b2                	add	a1,a1,a2
80009da2:	00054503          	lbu	a0,0(a0)
80009da6:	0005c583          	lbu	a1,0(a1)
80009daa:	8d6d                	and	a0,a0,a1
80009dac:	8082                	ret
80009dae:	4501                	li	a0,0
80009db0:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_iswctype:

80009db2 <__SEGGER_RTL_ascii_iswctype>:
80009db2:	07f00613          	li	a2,127
80009db6:	02a66263          	bltu	a2,a0,80009dda <__SEGGER_RTL_ascii_iswctype+0x28>
80009dba:	8000a637          	lui	a2,0x8000a
80009dbe:	f4c60613          	addi	a2,a2,-180 # 80009f4c <__SEGGER_RTL_ascii_ctype_map>
80009dc2:	9532                	add	a0,a0,a2
80009dc4:	8000a637          	lui	a2,0x8000a
80009dc8:	f0260613          	addi	a2,a2,-254 # 80009f02 <__SEGGER_RTL_ascii_ctype_mask>
80009dcc:	95b2                	add	a1,a1,a2
80009dce:	00054503          	lbu	a0,0(a0)
80009dd2:	0005c583          	lbu	a1,0(a1)
80009dd6:	8d6d                	and	a0,a0,a1
80009dd8:	8082                	ret
80009dda:	4501                	li	a0,0
80009ddc:	8082                	ret

Disassembly of section .segger.init.__SEGGER_init_zero:

8000a60c <__SEGGER_init_zero>:
8000a60c:	4008                	lw	a0,0(s0)
8000a60e:	404c                	lw	a1,4(s0)
8000a610:	0421                	addi	s0,s0,8
8000a612:	c591                	beqz	a1,8000a61e <.L__SEGGER_init_zero_Done>

8000a614 <.L__SEGGER_init_zero_Loop>:
8000a614:	00050023          	sb	zero,0(a0)
8000a618:	0505                	addi	a0,a0,1
8000a61a:	15fd                	addi	a1,a1,-1
8000a61c:	fde5                	bnez	a1,8000a614 <.L__SEGGER_init_zero_Loop>

8000a61e <.L__SEGGER_init_zero_Done>:
8000a61e:	8082                	ret

Disassembly of section .segger.init.__SEGGER_init_copy:

8000a620 <__SEGGER_init_copy>:
8000a620:	4008                	lw	a0,0(s0)
8000a622:	404c                	lw	a1,4(s0)
8000a624:	4410                	lw	a2,8(s0)
8000a626:	0431                	addi	s0,s0,12
8000a628:	ca09                	beqz	a2,8000a63a <.L__SEGGER_init_copy_Done>

8000a62a <.L__SEGGER_init_copy_Loop>:
8000a62a:	00058683          	lb	a3,0(a1)
8000a62e:	00d50023          	sb	a3,0(a0)
8000a632:	0505                	addi	a0,a0,1
8000a634:	0585                	addi	a1,a1,1
8000a636:	167d                	addi	a2,a2,-1
8000a638:	fa6d                	bnez	a2,8000a62a <.L__SEGGER_init_copy_Loop>

8000a63a <.L__SEGGER_init_copy_Done>:
8000a63a:	8082                	ret
