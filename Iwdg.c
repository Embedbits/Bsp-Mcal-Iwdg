/**
 * \author Mr.Nobody
 * \file Iwdg.c
 * \ingroup Iwdg
 * \brief Iwdg module common functionality
 *
 * Independent watchdog (IWDG_INSTANCE) is clocked by Low Speed Internal (LSI) oscillator.
 * Prescaler and reload value are calculated from required timeout and LSI
 * frequency provided by RCC module. Once started, the watchdog can not be
 * stopped by software (hardware limitation), it is stopped only by system reset
 * (except hardware watchdog mode selected by option bytes).
 *
 * STM32H7 IWDG provides key, prescaler, reload, status and window registers -
 * no early wakeup interrupt and no watchdog running flag. Early wakeup
 * configuration is therefore rejected, running state is kept by the module
 * (start key written) together with hardware watchdog option byte.
 *
 * STM32H7R / H7S IWDG (like STM32H5) has the early wakeup interrupt (EWCR, NVIC
 * vector IWDG), the running flag SR.ONF and dividers up to 1024 - early wakeup
 * is supported and the running state is read from ONF.
 *
 */
/* ============================== INCLUDES ================================== */
#include "Iwdg.h"                           /* Self include                   */
#include "Iwdg_Port.h"                      /* Own port file include          */
#include "Iwdg_Types.h"                     /* Module types definitions       */
#include "Rcc_Port.h"                       /* RCC handler functionality      */
#include "Nvic_Port.h"                      /* NVIC handler functionality     */
#include "Stm32_iwdg.h"                     /* IWDG peripheral functionality  */
/* ============================== TYPEDEFS ================================== */

/* ======================== FORWARD DECLARATIONS ============================ */

static iwdg_RequestState_t  Iwdg_Get_LsiClk          ( rcc_FreqHz_t * const lsiClk );
static iwdg_FunctionState_t Iwdg_Get_RunningState    ( void );
static iwdg_RequestState_t  Iwdg_Calc_Ticks          ( iwdg_Time_ms_t time, rcc_FreqHz_t lsiClk, iwdg_Divider_t divider, iwdg_Ticks_t * const ticks );
static iwdg_RequestState_t  Iwdg_Calc_Prescaler      ( iwdg_Time_ms_t timeout, rcc_FreqHz_t lsiClk, iwdg_Prescaler_t * const prescId, iwdg_Ticks_t * const ticks );
static iwdg_RequestState_t  Iwdg_Calc_OptionalTicks  ( iwdg_Time_ms_t time, rcc_FreqHz_t lsiClk, iwdg_Prescaler_t prescId, iwdg_Ticks_t timeoutTicks, uint32_t * const regVal );

static iwdg_RequestState_t  Iwdg_Check_UpdateDone    ( void );

static iwdg_RequestState_t  Iwdg_Set_Started         ( void );
static iwdg_RequestState_t  Iwdg_Set_Prescaler       ( iwdg_Prescaler_t prescId );
static iwdg_RequestState_t  Iwdg_Set_Reload          ( uint32_t reloadVal );
static iwdg_RequestState_t  Iwdg_Set_Window          ( uint32_t windowVal );
#if defined(IWDG_EWCR_EWIT)
static iwdg_RequestState_t  Iwdg_Set_EarlyWakeup     ( uint32_t ewitVal, iwdg_FunctionState_t ewiState );
static iwdg_RequestState_t  Iwdg_Set_IsrConfig       ( iwdg_Config_t * const config );

static void                 Iwdg_IsrHandler          ( void );
#endif

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Value of major version of SW module */
#define IWDG_MAJOR_VERSION              ( 1u )

/** Value of minor version of SW module */
#define IWDG_MINOR_VERSION              ( 0u )

/** Value of patch version of SW module */
#define IWDG_PATCH_VERSION              ( 0u )

/** Maximal wait time for configuration request confirmation */
#define IWDG_TIMEOUT_RAW                ( 0x84FCB )

/** Number of milliseconds in one second */
#define IWDG_MS_IN_SECOND               ( 1000u )

/** Divisor used to round integer division to the nearest value */
#define IWDG_ROUNDING_DIV               ( 2u )

/** Counter counts down to zero inclusive - number of ticks is register value + 1 */
#define IWDG_COUNTER_OFFSET             ( 1u )

/** Minimal number of watchdog counter ticks */
#define IWDG_TICKS_MIN                  ( 1u )

#if defined(IWDG1)
/** IWDG instance of the Cortex-M7 core (IWDG2 of dual-core devices belongs to Cortex-M4) */
#define IWDG_INSTANCE                   ( IWDG1 )
#else
/** IWDG instance (STM32H7R / H7S) */
#define IWDG_INSTANCE                   ( IWDG )
#endif

/** Maximal number of watchdog counter ticks (reload register width) */
#define IWDG_TICKS_MAX                  ( IWDG_RLR_RL + IWDG_COUNTER_OFFSET )

/** Window register value which disables the window function */
#define IWDG_WINDOW_DISABLED            ( IWDG_WINR_WIN )

#if defined(IWDG_EWCR_EWIT)
/** Early wakeup comparator value used when early wakeup interrupt is not used */
#define IWDG_EWIT_DISABLED              ( 0u )
#else
/** Prescaler register value PR[2:0] = 111 selects divider 256 as well (reference manual),
 *  the module writes \c LL_IWDG_PRESCALER_256 (110) only */
#define IWDG_PRESCALER_256_ALIAS        ( IWDG_PR_PR )
#endif

/** LL flag / state function return value signaling active state */
#define IWDG_LL_STATE_ACTIVE            ( 1u )

/** LL flag / state function return value signaling inactive state */
#define IWDG_LL_STATE_INACTIVE          ( 0u )

/** Default watchdog timeout used by \ref Iwdg_Get_DefaultConfig */
#define IWDG_DEFAULT_TIMEOUT_MS         ( 1000u )

/** Default early wakeup interrupt priority used by \ref Iwdg_Get_DefaultConfig */
#define IWDG_DEFAULT_IRQ_PRIO           ( 0u )

/* =============================== MACROS =================================== */

/* ========================== EXPORTED VARIABLES ============================ */

/* =========================== LOCAL VARIABLES ============================== */

/** \brief Prescaler configuration, indexed by \ref iwdg_Prescaler_t */
static const iwdg_PrescalerConfig_t iwdg_PrescalerLut[ ] =
{
    { .RegVal = LL_IWDG_PRESCALER_4   , .Divider = 4u    }, /**< \ref IWDG_PRESCALER_DIV_4    */
    { .RegVal = LL_IWDG_PRESCALER_8   , .Divider = 8u    }, /**< \ref IWDG_PRESCALER_DIV_8    */
    { .RegVal = LL_IWDG_PRESCALER_16  , .Divider = 16u   }, /**< \ref IWDG_PRESCALER_DIV_16   */
    { .RegVal = LL_IWDG_PRESCALER_32  , .Divider = 32u   }, /**< \ref IWDG_PRESCALER_DIV_32   */
    { .RegVal = LL_IWDG_PRESCALER_64  , .Divider = 64u   }, /**< \ref IWDG_PRESCALER_DIV_64   */
    { .RegVal = LL_IWDG_PRESCALER_128 , .Divider = 128u  }, /**< \ref IWDG_PRESCALER_DIV_128  */
    { .RegVal = LL_IWDG_PRESCALER_256 , .Divider = 256u  }, /**< \ref IWDG_PRESCALER_DIV_256  */
#if defined(LL_IWDG_PRESCALER_1024)
    { .RegVal = LL_IWDG_PRESCALER_512 , .Divider = 512u  }, /**< \ref IWDG_PRESCALER_DIV_512  */
    { .RegVal = LL_IWDG_PRESCALER_1024, .Divider = 1024u }, /**< \ref IWDG_PRESCALER_DIV_1024 */
#endif
};

_Static_assert( IWDG_PRESCALER_CNT == ( sizeof( iwdg_PrescalerLut ) / sizeof( iwdg_PrescalerConfig_t ) ), "IWDG prescaler LUT size mismatch" );

/** Automatic refresh from \ref Iwdg_Task state */
static iwdg_FunctionState_t iwdg_AutoRefreshState = IWDG_FUNCTION_INACTIVE;

#if defined(IWDG_EWCR_EWIT)
/** Early wakeup interrupt user callback */
static iwdg_EarlyWakeupIsrCallback_t *iwdg_EarlyWakeupIsr = IWDG_NULL_PTR;
#else
/** Watchdog started by the module (start key written). STM32H7 IWDG has no
 *  running flag, the watchdog is stopped only by system reset, which also
 *  clears this state. */
static iwdg_FunctionState_t iwdg_StartedState = IWDG_FUNCTION_INACTIVE;
#endif

/* ========================= EXPORTED FUNCTIONS ============================= */

/**
 * \brief Returns module SW version
 *
 * \return Module SW version
 */
iwdg_ModuleVersion_t Iwdg_Get_ModuleVersion( void )
{
    iwdg_ModuleVersion_t retVersion;

    retVersion.Major = IWDG_MAJOR_VERSION;
    retVersion.Minor = IWDG_MINOR_VERSION;
    retVersion.Patch = IWDG_PATCH_VERSION;

    return (retVersion);
}


/**
 * \brief Initializes and starts the independent watchdog.
 *
 * Prescaler and reload value are calculated from required timeout and LSI
 * frequency (smallest prescaler with the best resolution is used). Achieved
 * timeout can be read by \ref Iwdg_Get_Timeout. LSI is started by the RCC module
 * (\ref Rcc_Set_PeriphActive) before the calculation - the hardware starts it only
 * with the watchdog. Register configuration follows
 * the reference manual sequence: start (LSI is enabled by HW), write access
 * enable, prescaler, reload, early wakeup comparator (STM32H7R / H7S), wait for
 * register update, window (writing window reloads the counter - new prescaler
 * and reload value are used from now on, also with disabled window), write
 * access disable.
 *
 * \note  Once started, the watchdog can not be stopped. If the window is not used,
 *        \ref Iwdg_Task refreshes the watchdog automatically. With window,
 *        application has to refresh it by \ref Iwdg_Set_Refresh inside the window.
 *
 * \note  STM32H72x / H74x / H7A3 IWDG has no early wakeup interrupt -
 *        \ref iwdg_Config_t::EarlyWakeupIsr and \ref iwdg_Config_t::IrqPriority
 *        are not used. STM32H7R / H7S: the early wakeup interrupt is disabled in
 *        NVIC during the configuration and configured afterwards (if used).
 *
 * \pre   Configuration shall be valid: timeout achievable with LSI clock,
 *        window (if used) achievable and shorter than timeout, early wakeup
 *        time \ref IWDG_TIME_UNUSED (not supported by STM32H72x / H74x / H7A3,
 *        achievable and shorter than timeout on STM32H7R / H7S); otherwise
 *        \ref IWDG_REQUEST_ERROR is returned and no register is changed.
 *
 * \param config [in]: Pointer to IWDG configuration, see \ref iwdg_Config_t. Must not be IWDG_NULL_PTR.
 *
 * \return Function processing state. Returns \ref IWDG_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
iwdg_RequestState_t Iwdg_Init( iwdg_Config_t * const config )
{
    iwdg_RequestState_t  retState     = IWDG_REQUEST_ERROR;
    rcc_FreqHz_t         lsiClk       = 0u;
    iwdg_Prescaler_t     prescId      = IWDG_PRESCALER_CNT;
    iwdg_Ticks_t         timeoutTicks = 0u;
    uint32_t             windowVal    = IWDG_WINDOW_DISABLED;
#if defined(IWDG_EWCR_EWIT)
    uint32_t             ewitVal      = IWDG_EWIT_DISABLED;
    iwdg_FunctionState_t ewiState     = IWDG_FUNCTION_INACTIVE;
#endif

    if( IWDG_NULL_PTR != config )
    {
#if defined(IWDG_EWCR_EWIT)
        retState = IWDG_REQUEST_OK;
#else
        /* Early wakeup interrupt is not available on STM32H72x / H74x / H7A3 */
        if( IWDG_TIME_UNUSED == config->EarlyWakeup )
        {
            retState = IWDG_REQUEST_OK;
        }
        else
        {
            retState = IWDG_REQUEST_ERROR;
        }

#endif

        /*------------- Configuration calculation and validation -------------*/
        if( IWDG_REQUEST_OK == retState )
        {
            /* LSI is started by HW only with the watchdog - its frequency is known while it runs (AB#2250) */
            const rcc_RequestState_t rccState = Rcc_Set_PeriphActive( RCC_PERIPH_IWDG );

            if( RCC_REQUEST_OK == rccState )
            {
                retState = IWDG_REQUEST_OK;
            }
            else
            {
                retState = IWDG_REQUEST_ERROR;
            }
        }
        else
        {
            /* Early wakeup is not supported, keep error */
        }

        if( IWDG_REQUEST_OK == retState )
        {
            retState = Iwdg_Get_LsiClk( &lsiClk );
        }
        else
        {
            /* Early wakeup is not supported or LSI not started, keep error */
        }

        if( IWDG_REQUEST_OK == retState )
        {
            retState = Iwdg_Calc_Prescaler( config->Timeout, lsiClk, &prescId, &timeoutTicks );
        }
        else
        {
            /* LSI clock is not available, keep error */
        }

        if( ( IWDG_REQUEST_OK  == retState       ) &&
            ( IWDG_TIME_UNUSED != config->Window )    )
        {
            retState = Iwdg_Calc_OptionalTicks( config->Window, lsiClk, prescId, timeoutTicks, &windowVal );
        }
        else
        {
            /* Window is not used or previous step failed */
        }

#if defined(IWDG_EWCR_EWIT)
        if( ( IWDG_REQUEST_OK  == retState            ) &&
            ( IWDG_TIME_UNUSED != config->EarlyWakeup )    )
        {
            retState = Iwdg_Calc_OptionalTicks( config->EarlyWakeup, lsiClk, prescId, timeoutTicks, &ewitVal );
            ewiState = IWDG_FUNCTION_ACTIVE;
        }
        else
        {
            /* Early wakeup interrupt is not used or previous step failed */
        }

        /*---------------- Early wakeup interrupt deactivation ---------------*/
        if( IWDG_REQUEST_OK == retState )
        {
            const nvic_RequestState_t nvicState = Nvic_Set_PeriphIrq_Inactive( NVIC_PERIPH_IRQ_IWDG );

            if( NVIC_REQUEST_OK != nvicState )
            {
                retState = IWDG_REQUEST_ERROR;
            }
            else
            {
                /* Interrupt is disabled during reconfiguration */
            }
        }
        else
        {
            /* Invalid configuration, nothing is written */
        }
#endif

        /*--------------------- Watchdog configuration -----------------------*/
        if( IWDG_REQUEST_OK == retState )
        {
            iwdg_AutoRefreshState = IWDG_FUNCTION_INACTIVE;

            retState = Iwdg_Set_Started();
        }
        else
        {
            /* Invalid configuration, nothing is written */
        }

        if( IWDG_REQUEST_OK == retState )
        {
            LL_IWDG_EnableWriteAccess( IWDG_INSTANCE );

            retState = Iwdg_Set_Prescaler( prescId );

            if( IWDG_REQUEST_OK == retState )
            {
                retState = Iwdg_Set_Reload( timeoutTicks - IWDG_COUNTER_OFFSET );
            }
            else
            {
                /* Previous step failed */
            }

#if defined(IWDG_EWCR_EWIT)
            if( IWDG_REQUEST_OK == retState )
            {
                retState = Iwdg_Set_EarlyWakeup( ewitVal, ewiState );
            }
            else
            {
                /* Previous step failed */
            }
#endif

            if( IWDG_REQUEST_OK == retState )
            {
                /* Window register write reloads the counter with new configuration */
                retState = Iwdg_Set_Window( windowVal );
            }
            else
            {
                /* Previous step failed */
            }

            LL_IWDG_DisableWriteAccess( IWDG_INSTANCE );
        }
        else
        {
            /* Invalid configuration or watchdog not started, nothing is written */
        }

#if defined(IWDG_EWCR_EWIT)
        /*--------------- Early wakeup interrupt configuration ---------------*/
        if( ( IWDG_REQUEST_OK      == retState ) &&
            ( IWDG_FUNCTION_ACTIVE == ewiState )    )
        {
            retState = Iwdg_Set_IsrConfig( config );
        }
        else
        {
            /* Early wakeup interrupt is not used or previous step failed */
        }
#endif

        if( ( IWDG_REQUEST_OK  == retState       ) &&
            ( IWDG_TIME_UNUSED == config->Window )    )
        {
            /* Refresh at any time is allowed only without window */
            iwdg_AutoRefreshState = IWDG_FUNCTION_ACTIVE;
        }
        else
        {
            /* Application has to refresh the watchdog inside the window, or configuration failed */
        }
    }
    else
    {
        /* IWDG_NULL_PTR configuration */
        retState = IWDG_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Deinitializes module Iwdg
 *
 * Stops automatic refresh from \ref Iwdg_Task. STM32H7R / H7S: disables early
 * wakeup interrupt in NVIC and removes user callback.
 *
 * \note  Running watchdog can not be stopped (HW limitation). After Deinit the
 *        application has to refresh it by \ref Iwdg_Set_Refresh, otherwise
 *        the MCU is reset after timeout.
 *
 * \return Function processing state. Returns \ref IWDG_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
iwdg_RequestState_t Iwdg_Deinit( void )
{
    iwdg_RequestState_t retState = IWDG_REQUEST_OK;

    iwdg_AutoRefreshState = IWDG_FUNCTION_INACTIVE;

#if defined(IWDG_EWCR_EWIT)
    const nvic_RequestState_t nvicState = Nvic_Set_PeriphIrq_Inactive( NVIC_PERIPH_IRQ_IWDG );

    iwdg_EarlyWakeupIsr = IWDG_NULL_PTR;

    if( NVIC_REQUEST_OK != nvicState )
    {
        retState = IWDG_REQUEST_ERROR;
    }
    else
    {
        /* Early wakeup interrupt disabled */
    }
#endif

    return ( retState );
}


/**
 * \brief Main task of module Iwdg
 *
 * Refreshes the watchdog automatically, if the module was initialized without
 * window (see \ref Iwdg_Init). Shall be called periodically with period shorter
 * than configured timeout. With window, or after \ref Iwdg_Deinit, the task does
 * nothing and the application refreshes the watchdog by \ref Iwdg_Set_Refresh.
 */
void Iwdg_Task( void )
{
    if( IWDG_FUNCTION_ACTIVE == iwdg_AutoRefreshState )
    {
        (void)Iwdg_Set_Refresh();
    }
    else
    {
        /* Automatic refresh is not active */
    }
}


/**
 * \brief Fills configuration structure with default values.
 *
 * Default configuration: timeout 1 s, window and early wakeup interrupt unused.
 *
 * \param config [out]: Pointer to store default configuration. Must not be IWDG_NULL_PTR.
 *
 * \return Function processing state. Returns \ref IWDG_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
iwdg_RequestState_t Iwdg_Get_DefaultConfig( iwdg_Config_t * const config )
{
    iwdg_RequestState_t retState = IWDG_REQUEST_ERROR;

    if( IWDG_NULL_PTR != config )
    {
        config->Timeout        = IWDG_DEFAULT_TIMEOUT_MS;
        config->Window         = IWDG_TIME_UNUSED;
        config->EarlyWakeup    = IWDG_TIME_UNUSED;
        config->EarlyWakeupIsr = IWDG_NULL_PTR;
        config->IrqPriority    = IWDG_DEFAULT_IRQ_PRIO;

        retState = IWDG_REQUEST_OK;
    }
    else
    {
        retState = IWDG_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Returns watchdog running state.
 *
 * STM32H72x / H74x / H7A3 IWDG has no running flag. The watchdog is running, if
 * it was started by \ref Iwdg_Init since the last reset, or if the hardware
 * watchdog mode is selected by option bytes (IWDG_SW cleared - watchdog started
 * after reset). STM32H7R / H7S: running flag SR.ONF.
 *
 * \note  Watchdog is stopped by any system reset, except hardware watchdog mode
 *        (option bytes). Active state read before \ref Iwdg_Init after reset
 *        therefore signals hardware watchdog mode.
 *
 * \param state [out]: Pointer to store watchdog state, \ref IWDG_FUNCTION_ACTIVE
 *                     if the watchdog is running. Must not be IWDG_NULL_PTR.
 *
 * \return Function processing state. Returns \ref IWDG_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
iwdg_RequestState_t Iwdg_Get_State( iwdg_FunctionState_t * const state )
{
    iwdg_RequestState_t retState = IWDG_REQUEST_ERROR;

    if( IWDG_NULL_PTR != state )
    {
        *state   = Iwdg_Get_RunningState();
        retState = IWDG_REQUEST_OK;
    }
    else
    {
        retState = IWDG_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Returns configured watchdog timeout.
 *
 * Timeout is calculated from prescaler and reload registers and LSI frequency
 * provided by RCC module (rounded to the nearest ms). Prescaler register value
 * PR[2:0] = 111 (written e.g. by bootloader) selects divider 256 as 110
 * (STM32H7R / H7S: PR[3:0] = 1xxx selects divider 1024).
 *
 * \pre   No register update may be in progress (SR update flags cleared within
 *        timeout); otherwise \ref IWDG_REQUEST_ERROR.
 *
 * \param timeout [out]: Pointer to store timeout in ms. Must not be IWDG_NULL_PTR.
 *
 * \return Function processing state. Returns \ref IWDG_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
iwdg_RequestState_t Iwdg_Get_Timeout( iwdg_Time_ms_t * const timeout )
{
    iwdg_RequestState_t retState = IWDG_REQUEST_ERROR;
    rcc_FreqHz_t        lsiClk   = 0u;
    iwdg_Prescaler_t    prescId  = IWDG_PRESCALER_CNT;

    if( IWDG_NULL_PTR != timeout )
    {
        retState = Iwdg_Get_LsiClk( &lsiClk );

        if( IWDG_REQUEST_OK == retState )
        {
            retState = Iwdg_Check_UpdateDone();
        }
        else
        {
            /* LSI clock is not available */
        }

        if( IWDG_REQUEST_OK == retState )
        {
            const uint32_t     prescReg  = LL_IWDG_GetPrescaler( IWDG_INSTANCE );
            const iwdg_Ticks_t ticks     = LL_IWDG_GetReloadCounter( IWDG_INSTANCE ) + IWDG_COUNTER_OFFSET;

            for( iwdg_Prescaler_t searchId = IWDG_PRESCALER_DIV_4; IWDG_PRESCALER_CNT > searchId; searchId ++ )
            {
                if( iwdg_PrescalerLut[ searchId ].RegVal == prescReg )
                {
                    prescId = searchId;
                    break;
                }
                else
                {
                    /* Continue with next prescaler */
                }
            }

#if defined(IWDG_EWCR_EWIT)
            if( ( LL_IWDG_PRESCALER_1024 <= prescReg ) &&
                ( IWDG_PR_PR             >= prescReg )    )
            {
                /* All register values 1xxx select divider 1024 */
                prescId = IWDG_PRESCALER_DIV_1024;
            }
            else
            {
                /* Prescaler identified by LUT search (or unknown) */
            }
#else
            if( IWDG_PRESCALER_256_ALIAS == prescReg )
            {
                /* Second register value of divider 256 */
                prescId = IWDG_PRESCALER_DIV_256;
            }
            else
            {
                /* Prescaler identified by LUT search (or unknown) */
            }
#endif

            if( IWDG_PRESCALER_CNT > prescId )
            {
                const uint64_t tickTime = (uint64_t)ticks * iwdg_PrescalerLut[ prescId ].Divider * IWDG_MS_IN_SECOND;

                *timeout = (iwdg_Time_ms_t)( ( tickTime + ( lsiClk / IWDG_ROUNDING_DIV ) ) / lsiClk );

                retState = IWDG_REQUEST_OK;
            }
            else
            {
                /* Unknown prescaler register value */
                retState = IWDG_REQUEST_ERROR;
            }
        }
        else
        {
            /* Register update is still in progress */
        }
    }
    else
    {
        retState = IWDG_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Refreshes (reloads) the watchdog counter.
 *
 * \note  Key register is write only, the refresh can not be verified by read-back.
 *
 * \pre   Watchdog shall be running (see \ref Iwdg_Get_State); otherwise
 *        \ref IWDG_REQUEST_ERROR and no register is changed.
 *
 * \return Function processing state. Returns \ref IWDG_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
iwdg_RequestState_t Iwdg_Set_Refresh( void )
{
    iwdg_RequestState_t        retState     = IWDG_REQUEST_ERROR;
    const iwdg_FunctionState_t runningState = Iwdg_Get_RunningState();

    if( IWDG_FUNCTION_ACTIVE == runningState )
    {
        LL_IWDG_ReloadCounter( IWDG_INSTANCE );

        retState = IWDG_REQUEST_OK;
    }
    else
    {
        /* Watchdog is not running */
        retState = IWDG_REQUEST_ERROR;
    }

    return ( retState );
}

/* =========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief Returns IWDG kernel clock (LSI) frequency from RCC module.
 *
 * \param lsiClk [out]: Pointer to store LSI frequency in Hz. Must not be IWDG_NULL_PTR.
 *
 * \return Function processing state. Returns \ref IWDG_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
static iwdg_RequestState_t Iwdg_Get_LsiClk( rcc_FreqHz_t * const lsiClk )
{
    iwdg_RequestState_t retState = IWDG_REQUEST_ERROR;

    if( IWDG_NULL_PTR != lsiClk )
    {
        const rcc_RequestState_t rccState = Rcc_Get_PeriphClk( RCC_PERIPH_IWDG, lsiClk );

        if( ( RCC_REQUEST_OK == rccState ) &&
            ( 0u              < *lsiClk  )    )
        {
            retState = IWDG_REQUEST_OK;
        }
        else
        {
            retState = IWDG_REQUEST_ERROR;
        }
    }
    else
    {
        retState = IWDG_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Returns watchdog running state.
 *
 * Watchdog is running if it was started by the module, or if the hardware
 * watchdog mode is selected by option bytes (FLASH OPTSR IWDG1_SW cleared).
 * STM32H7R / H7S: watchdog enable flag SR.ONF (set by start key or hardware
 * watchdog option).
 *
 * \return \ref IWDG_FUNCTION_ACTIVE if the watchdog is running, otherwise
 *         \ref IWDG_FUNCTION_INACTIVE.
 */
static iwdg_FunctionState_t Iwdg_Get_RunningState( void )
{
    iwdg_FunctionState_t retState = IWDG_FUNCTION_INACTIVE;
#if defined(IWDG_EWCR_EWIT)
    const uint32_t       onState  = LL_IWDG_IsActiveFlag_ONF( IWDG_INSTANCE );

    if( IWDG_LL_STATE_ACTIVE == onState )
    {
        retState = IWDG_FUNCTION_ACTIVE;
    }
    else
    {
        /* Watchdog not started */
        retState = IWDG_FUNCTION_INACTIVE;
    }
#else
    const uint32_t       swWdg    = READ_BIT( FLASH->OPTSR_CUR, FLASH_OPTSR_IWDG1_SW );

    if( ( IWDG_FUNCTION_ACTIVE == iwdg_StartedState ) ||
        ( 0u                   == swWdg             )    )
    {
        retState = IWDG_FUNCTION_ACTIVE;
    }
    else
    {
        /* Software watchdog mode and watchdog not started */
        retState = IWDG_FUNCTION_INACTIVE;
    }
#endif

    return ( retState );
}


/**
 * \brief Calculates number of watchdog counter ticks for required time.
 *
 * \param time     [in]: Required time in ms
 * \param lsiClk   [in]: LSI frequency in Hz, must be non-zero
 * \param divider  [in]: Prescaler divider value, must be non-zero
 * \param ticks   [out]: Pointer to store number of ticks (rounded to the nearest). Must not be IWDG_NULL_PTR.
 *
 * \return Returns \ref IWDG_REQUEST_OK if the number of ticks is in range
 *         \ref IWDG_TICKS_MIN - \ref IWDG_TICKS_MAX. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
static iwdg_RequestState_t Iwdg_Calc_Ticks( iwdg_Time_ms_t time, rcc_FreqHz_t lsiClk, iwdg_Divider_t divider, iwdg_Ticks_t * const ticks )
{
    iwdg_RequestState_t retState = IWDG_REQUEST_ERROR;

    if( ( IWDG_NULL_PTR != ticks   ) &&
        ( 0u             < lsiClk  ) &&
        ( 0u             < divider )    )
    {
        const uint64_t tickPeriod = (uint64_t)divider * IWDG_MS_IN_SECOND;
        const uint64_t tickCnt    = ( ( (uint64_t)time * lsiClk ) + ( tickPeriod / IWDG_ROUNDING_DIV ) ) / tickPeriod;

        if( ( IWDG_TICKS_MIN <= tickCnt ) &&
            ( IWDG_TICKS_MAX >= tickCnt )    )
        {
            *ticks   = (iwdg_Ticks_t)tickCnt;
            retState = IWDG_REQUEST_OK;
        }
        else
        {
            /* Time is not achievable with this prescaler */
            retState = IWDG_REQUEST_ERROR;
        }
    }
    else
    {
        retState = IWDG_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Selects the smallest prescaler which can achieve required timeout.
 *
 * \param timeout  [in]: Required timeout in ms, must be non-zero
 * \param lsiClk   [in]: LSI frequency in Hz
 * \param prescId [out]: Pointer to store prescaler identification. Must not be IWDG_NULL_PTR.
 * \param ticks   [out]: Pointer to store number of timeout ticks. Must not be IWDG_NULL_PTR.
 *
 * \return Function processing state. Returns \ref IWDG_REQUEST_OK if timeout
 *         is achievable. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
static iwdg_RequestState_t Iwdg_Calc_Prescaler( iwdg_Time_ms_t timeout, rcc_FreqHz_t lsiClk, iwdg_Prescaler_t * const prescId, iwdg_Ticks_t * const ticks )
{
    iwdg_RequestState_t retState = IWDG_REQUEST_ERROR;

    if( ( IWDG_NULL_PTR    != prescId ) &&
        ( IWDG_NULL_PTR    != ticks   ) &&
        ( IWDG_TIME_UNUSED != timeout )    )
    {
        for( iwdg_Prescaler_t searchId = IWDG_PRESCALER_DIV_4; IWDG_PRESCALER_CNT > searchId; searchId ++ )
        {
            retState = Iwdg_Calc_Ticks( timeout, lsiClk, iwdg_PrescalerLut[ searchId ].Divider, ticks );

            if( IWDG_REQUEST_OK == retState )
            {
                *prescId = searchId;
                break;
            }
            else
            {
                /* Timeout is too long for this prescaler, try next one */
            }
        }
    }
    else
    {
        retState = IWDG_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Calculates register value of optional time function (window, early
 *        wakeup on STM32H7R / H7S).
 *
 * Window / early wakeup comparator is compared with down-counting counter,
 * register value therefore represents remaining time to timeout.
 *
 * \param time          [in]: Required time before timeout in ms
 * \param lsiClk        [in]: LSI frequency in Hz
 * \param prescId       [in]: Selected prescaler, value from \ref iwdg_Prescaler_t
 * \param timeoutTicks  [in]: Number of timeout ticks
 * \param regVal       [out]: Pointer to store register value. Must not be IWDG_NULL_PTR.
 *
 * \return Returns \ref IWDG_REQUEST_OK if required time is achievable and
 *         shorter than timeout. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
static iwdg_RequestState_t Iwdg_Calc_OptionalTicks( iwdg_Time_ms_t time, rcc_FreqHz_t lsiClk, iwdg_Prescaler_t prescId, iwdg_Ticks_t timeoutTicks, uint32_t * const regVal )
{
    iwdg_RequestState_t retState = IWDG_REQUEST_ERROR;
    iwdg_Ticks_t        ticks    = 0u;

    if( ( IWDG_NULL_PTR      != regVal  ) &&
        ( IWDG_PRESCALER_CNT  > prescId )    )
    {
        retState = Iwdg_Calc_Ticks( time, lsiClk, iwdg_PrescalerLut[ prescId ].Divider, &ticks );

        if( ( IWDG_REQUEST_OK == retState     ) &&
            ( timeoutTicks     > ticks        )    )
        {
            *regVal = ticks - IWDG_COUNTER_OFFSET;
        }
        else
        {
            /* Time is not achievable or not shorter than timeout */
            retState = IWDG_REQUEST_ERROR;
        }
    }
    else
    {
        retState = IWDG_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Waits until all register updates are finished.
 *
 * Checks status register update flags (PVU, RVU, WVU). A register protected by
 * an update flag may be written only when the flag is cleared.
 *
 * \return Returns \ref IWDG_REQUEST_OK if all update flags are cleared within
 *         timeout. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
static iwdg_RequestState_t Iwdg_Check_UpdateDone( void )
{
    iwdg_RequestState_t retState   = IWDG_REQUEST_ERROR;
    uint32_t            readyState = IWDG_LL_STATE_INACTIVE;

    for( uint32_t iterationCnt = 0u; IWDG_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
    {
        readyState = LL_IWDG_IsReady( IWDG_INSTANCE );

        if( IWDG_LL_STATE_ACTIVE == readyState )
        {
            retState = IWDG_REQUEST_OK;
            break;
        }
        else
        {
            /* Register update is still in progress */
            retState = IWDG_REQUEST_ERROR;
        }
    }

    return ( retState );
}


/**
 * \brief Starts the watchdog (LSI is enabled by HW).
 *
 * STM32H72x / H74x / H7A3 IWDG has no running flag, start can not be verified by
 * read-back. Running LSI clock domain is verified by the following register
 * updates (prescaler, reload and window update flags are cleared by the LSI
 * clocked domain). STM32H7R / H7S: start is verified by watchdog enable flag
 * (ONF).
 *
 * \return Function processing state. Returns \ref IWDG_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
static iwdg_RequestState_t Iwdg_Set_Started( void )
{
    iwdg_RequestState_t retState = IWDG_REQUEST_ERROR;

    LL_IWDG_Enable( IWDG_INSTANCE );

#if defined(IWDG_EWCR_EWIT)
    for( uint32_t iterationCnt = 0u; IWDG_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
    {
        const uint32_t onState = LL_IWDG_IsActiveFlag_ONF( IWDG_INSTANCE );

        if( IWDG_LL_STATE_ACTIVE == onState )
        {
            retState = IWDG_REQUEST_OK;
            break;
        }
        else
        {
            /* Watchdog has not been started yet */
            retState = IWDG_REQUEST_ERROR;
        }
    }
#else
    iwdg_StartedState = IWDG_FUNCTION_ACTIVE;

    retState = IWDG_REQUEST_OK;
#endif

    return ( retState );
}


/**
 * \brief Configures watchdog prescaler.
 *
 * \pre   Register write access shall be enabled and no prescaler update may be
 *        in progress; otherwise \ref IWDG_REQUEST_ERROR and no register is changed.
 *
 * \param prescId [in]: Prescaler identification, value from \ref iwdg_Prescaler_t
 *
 * \return Function processing state. Returns \ref IWDG_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
static iwdg_RequestState_t Iwdg_Set_Prescaler( iwdg_Prescaler_t prescId )
{
    iwdg_RequestState_t retState   = IWDG_REQUEST_ERROR;
    uint32_t            readyState = IWDG_LL_STATE_INACTIVE;
    uint32_t            regValue   = 0u;

    if( IWDG_PRESCALER_CNT > prescId )
    {
        retState = Iwdg_Check_UpdateDone();

        if( IWDG_REQUEST_OK == retState )
        {
            LL_IWDG_SetPrescaler( IWDG_INSTANCE, iwdg_PrescalerLut[ prescId ].RegVal );

            for( uint32_t iterationCnt = 0u; IWDG_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
            {
                readyState = LL_IWDG_IsActiveFlag_PVU( IWDG_INSTANCE );
                regValue   = LL_IWDG_GetPrescaler( IWDG_INSTANCE );

                if( ( IWDG_LL_STATE_INACTIVE             == readyState ) &&
                    ( iwdg_PrescalerLut[ prescId ].RegVal == regValue   )    )
                {
                    retState = IWDG_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Prescaler has not been updated yet */
                    retState = IWDG_REQUEST_ERROR;
                }
            }
        }
        else
        {
            /* Previous update is in progress, nothing is written */
        }
    }
    else
    {
        retState = IWDG_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Configures watchdog counter reload value.
 *
 * \note  New reload value is loaded to the counter by the next refresh.
 *
 * \pre   Register write access shall be enabled and no reload value update may
 *        be in progress; otherwise \ref IWDG_REQUEST_ERROR and no register is changed.
 *
 * \param reloadVal [in]: Reload register value (0 - \c IWDG_RLR_RL)
 *
 * \return Function processing state. Returns \ref IWDG_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
static iwdg_RequestState_t Iwdg_Set_Reload( uint32_t reloadVal )
{
    iwdg_RequestState_t retState   = IWDG_REQUEST_ERROR;
    uint32_t            readyState = IWDG_LL_STATE_INACTIVE;
    uint32_t            regValue   = 0u;

    if( IWDG_RLR_RL >= reloadVal )
    {
        retState = Iwdg_Check_UpdateDone();

        if( IWDG_REQUEST_OK == retState )
        {
            LL_IWDG_SetReloadCounter( IWDG_INSTANCE, reloadVal );

            for( uint32_t iterationCnt = 0u; IWDG_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
            {
                readyState = LL_IWDG_IsActiveFlag_RVU( IWDG_INSTANCE );
                regValue   = LL_IWDG_GetReloadCounter( IWDG_INSTANCE );

                if( ( IWDG_LL_STATE_INACTIVE == readyState ) &&
                    ( reloadVal              == regValue   )    )
                {
                    retState = IWDG_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Reload value has not been updated yet */
                    retState = IWDG_REQUEST_ERROR;
                }
            }
        }
        else
        {
            /* Previous update is in progress, nothing is written */
        }
    }
    else
    {
        retState = IWDG_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Configures watchdog window value.
 *
 * \note  Window register write reloads the watchdog counter.
 *
 * \pre   Register write access shall be enabled and no register update may be
 *        in progress; otherwise \ref IWDG_REQUEST_ERROR and no register is changed.
 *
 * \param windowVal [in]: Window register value (0 - \ref IWDG_WINDOW_DISABLED)
 *
 * \return Function processing state. Returns \ref IWDG_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
static iwdg_RequestState_t Iwdg_Set_Window( uint32_t windowVal )
{
    iwdg_RequestState_t retState   = IWDG_REQUEST_ERROR;
    uint32_t            readyState = IWDG_LL_STATE_INACTIVE;
    uint32_t            regValue   = 0u;

    if( IWDG_WINDOW_DISABLED >= windowVal )
    {
        /* All updates shall be finished before window write (reference manual sequence) */
        retState = Iwdg_Check_UpdateDone();

        if( IWDG_REQUEST_OK == retState )
        {
            LL_IWDG_SetWindow( IWDG_INSTANCE, windowVal );

            for( uint32_t iterationCnt = 0u; IWDG_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
            {
                readyState = LL_IWDG_IsActiveFlag_WVU( IWDG_INSTANCE );
                regValue   = LL_IWDG_GetWindow( IWDG_INSTANCE );

                if( ( IWDG_LL_STATE_INACTIVE == readyState ) &&
                    ( windowVal              == regValue   )    )
                {
                    retState = IWDG_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Window value has not been updated yet */
                    retState = IWDG_REQUEST_ERROR;
                }
            }
        }
        else
        {
            /* Previous update is in progress, nothing is written */
        }
    }
    else
    {
        retState = IWDG_REQUEST_ERROR;
    }

    return ( retState );
}

#if defined(IWDG_EWCR_EWIT)

/**
 * \brief Configures early wakeup interrupt comparator and interrupt enable.
 *
 * \pre   Register write access shall be enabled and no early wakeup update may
 *        be in progress; otherwise \ref IWDG_REQUEST_ERROR and no register is changed.
 *
 * \param ewitVal  [in]: Early wakeup comparator value (0 - \c IWDG_EWCR_EWIT)
 * \param ewiState [in]: Early wakeup interrupt state, value from \ref iwdg_FunctionState_t
 *
 * \return Function processing state. Returns \ref IWDG_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
static iwdg_RequestState_t Iwdg_Set_EarlyWakeup( uint32_t ewitVal, iwdg_FunctionState_t ewiState )
{
    iwdg_RequestState_t retState    = IWDG_REQUEST_ERROR;
    uint32_t            readyState  = IWDG_LL_STATE_INACTIVE;
    uint32_t            regValue    = 0u;
    uint32_t            reqItState  = IWDG_LL_STATE_INACTIVE;

    if( ( IWDG_EWCR_EWIT       >= ewitVal  ) &&
        ( IWDG_FUNCTION_ACTIVE >= ewiState )    )
    {
        retState = Iwdg_Check_UpdateDone();

        if( IWDG_REQUEST_OK == retState )
        {
            LL_IWDG_SetEwiTime( IWDG_INSTANCE, ewitVal );

            for( uint32_t iterationCnt = 0u; IWDG_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
            {
                readyState = LL_IWDG_IsActiveFlag_EWU( IWDG_INSTANCE );
                regValue   = LL_IWDG_GetEwiTime( IWDG_INSTANCE );

                if( ( IWDG_LL_STATE_INACTIVE == readyState ) &&
                    ( ewitVal                == regValue   )    )
                {
                    retState = IWDG_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Comparator value has not been updated yet */
                    retState = IWDG_REQUEST_ERROR;
                }
            }
        }
        else
        {
            /* Previous update is in progress, nothing is written */
        }

        if( IWDG_REQUEST_OK == retState )
        {
            if( IWDG_FUNCTION_ACTIVE == ewiState )
            {
                LL_IWDG_EnableIT_EWI( IWDG_INSTANCE );
                reqItState = IWDG_LL_STATE_ACTIVE;
            }
            else
            {
                LL_IWDG_DisableIT_EWI( IWDG_INSTANCE );
                reqItState = IWDG_LL_STATE_INACTIVE;
            }

            for( uint32_t iterationCnt = 0u; IWDG_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
            {
                readyState = LL_IWDG_IsActiveFlag_EWU( IWDG_INSTANCE );
                regValue   = LL_IWDG_IsEnabledIT_EWI( IWDG_INSTANCE );

                if( ( IWDG_LL_STATE_INACTIVE == readyState ) &&
                    ( reqItState             == regValue   )    )
                {
                    retState = IWDG_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Interrupt enable has not been updated yet */
                    retState = IWDG_REQUEST_ERROR;
                }
            }
        }
        else
        {
            /* Comparator configuration failed */
        }
    }
    else
    {
        retState = IWDG_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Configures early wakeup interrupt in NVIC module.
 *
 * \param config [in]: Pointer to IWDG configuration. Must not be IWDG_NULL_PTR.
 *
 * \return Function processing state. Returns \ref IWDG_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref IWDG_REQUEST_ERROR.
 */
static iwdg_RequestState_t Iwdg_Set_IsrConfig( iwdg_Config_t * const config )
{
    iwdg_RequestState_t retState  = IWDG_REQUEST_ERROR;
    nvic_RequestState_t nvicState = NVIC_REQUEST_ERROR;

    if( IWDG_NULL_PTR != config )
    {
        iwdg_EarlyWakeupIsr = config->EarlyWakeupIsr;

        nvicState = Nvic_Set_PeriphIrq_Handler( NVIC_PERIPH_IRQ_IWDG, Iwdg_IsrHandler );

        if( NVIC_REQUEST_OK == nvicState )
        {
            nvicState = Nvic_Set_PeriphIrq_Prio( NVIC_PERIPH_IRQ_IWDG, config->IrqPriority );
        }
        else
        {
            /* Handler configuration failed */
        }

        if( NVIC_REQUEST_OK == nvicState )
        {
            nvicState = Nvic_Set_PeriphIrq_Active( NVIC_PERIPH_IRQ_IWDG );
        }
        else
        {
            /* Priority configuration failed */
        }

        if( NVIC_REQUEST_OK == nvicState )
        {
            retState = IWDG_REQUEST_OK;
        }
        else
        {
            retState = IWDG_REQUEST_ERROR;
        }
    }
    else
    {
        retState = IWDG_REQUEST_ERROR;
    }

    return ( retState );
}

#endif

/* =========================== INTERRUPT HANDLERS =========================== */

#if defined(IWDG_EWCR_EWIT)
/**
 * \brief IWDG early wakeup interrupt handler.
 *
 * Acknowledges early wakeup flag and calls user callback.
 *
 * \note  Early wakeup flag is an event flag acknowledged by write only bit,
 *        acknowledge is not verified by read-back.
 */
static void Iwdg_IsrHandler( void )
{
    const uint32_t ewiFlag = LL_IWDG_IsActiveFlag_EWIF( IWDG_INSTANCE );

    if( IWDG_LL_STATE_ACTIVE == ewiFlag )
    {
        LL_IWDG_EnableWriteAccess( IWDG_INSTANCE );
        LL_IWDG_ClearFlag_EWIF( IWDG_INSTANCE );
        LL_IWDG_DisableWriteAccess( IWDG_INSTANCE );

        if( IWDG_NULL_PTR != iwdg_EarlyWakeupIsr )
        {
            iwdg_EarlyWakeupIsr();
        }
        else
        {
            /* User callback is not configured */
        }
    }
    else
    {
        /* Early wakeup interrupt is not pending */
    }
}
#endif

/* ================================ TASKS =================================== */
