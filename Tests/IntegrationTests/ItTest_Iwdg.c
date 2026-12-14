/**
 * \author Mr.Nobody
 * \file ItTest_Iwdg.c
 * \ingroup Iwdg
 * \brief Integration tests of Independent watchdog (IWDG) module on target.
 *
 * Iwdg module runs on the MCU together with real RCC module and hardware (LSI
 * clock). Tests verify behavior which cannot be verified by unit tests
 * (emulated registers): watchdog start, register update synchronization with
 * LSI clock, reset of the MCU after timeout, refresh and reconfiguration of
 * running watchdog, window violation reset.
 *
 * Tests expecting reset of the MCU use stages of the integration testing
 * (\c IntegrationTesting_Set_ResetExpected), stage 1 checks the reset source
 * through RCC module. Running watchdog is stopped by the system reset done by
 * the test runner after every test case.
 *
 * Used resources:
 * - IWDG, LSI clock
 * - SysTick (1 ms interrupt of the RCC module, Cortex-M0+ has no DWT) - reference time base
 *   (\ref ItIwdg_Get_Time_ms), stops counting while the core is halted by the debugger as the IWDG does
 *   (DBGMCU freeze, see ItTarget_Iwdg.c), no external wiring
 *
 * \note LSI frequency tolerance is covered by tolerances of time checks.
 *       STM32C0 IWDG has no early wakeup interrupt - the configuration is
 *       rejected by the module.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Iwdg_Port.h"                      /* Module under test              */
#include "Rcc_Port.h"                       /* Reset source, SysTick interval */
#include "Nvic_Port.h"                      /* SysTick handler                */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

static void             ItIwdg_Init_RefTime    ( void );
static void             ItIwdg_SysTickHandler  ( void );
static iwdg_Time_ms_t   ItIwdg_Get_Time_ms     ( void );
static void             ItIwdg_Restart_RefTime ( void );
static void             ItIwdg_Wait_Until_ms   ( iwdg_Time_ms_t time_ms, iwdg_FunctionState_t taskState );
static void             ItIwdg_Init_Watchdog   ( iwdg_Time_ms_t timeout, iwdg_Time_ms_t window );
static void             ItIwdg_Check_IwdgReset ( void );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Watchdog timeout used by tests [ms] */
#define IT_IWDG_TIMEOUT_MS                  ( 100u )

/** Long watchdog timeout used by reconfiguration test [ms] */
#define IT_IWDG_LONG_TIMEOUT_MS             ( 2000u )

/** Time without refresh after which the reset must have occurred [ms] */
#define IT_IWDG_RESET_WAIT_MS               ( 1000u )

/** Watchdog timeout of the window tests [ms] - with the window IT_IWDG_TIMEOUT_MS the refresh is allowed only
 *  in the last 100 ms */
#define IT_IWDG_WINDOW_TIMEOUT_MS           ( 200u )

/** Early wakeup time before the timeout [ms] (not supported by STM32C0 IWDG) */
#define IT_IWDG_EARLY_WAKEUP_MS             ( 50u )

/** Time during which a refreshed watchdog must not reset the MCU [ms] (5 timeouts) */
#define IT_IWDG_RUN_TIME_MS                 ( 500u )

/** Time of the refresh with the long timeout before the reconfiguration [ms] */
#define IT_IWDG_RECONFIG_TIME_MS            ( 300u )

/** Period of the manual refresh without window [ms] (half of the timeout) */
#define IT_IWDG_REFRESH_PERIOD_MS           ( 50u )

/** Count of the manual refreshes without window (5 timeouts) */
#define IT_IWDG_REFRESH_CNT                 ( 10u )

/** Period of the refresh inside the window [ms] (middle of the window, 100 - 200 ms after the refresh) */
#define IT_IWDG_WINDOW_REFRESH_MS           ( 150u )

/** Count of the refreshes inside the window */
#define IT_IWDG_WINDOW_REFRESH_CNT          ( 3u )

/** Time of the window violation test without reset [ms] (half of the closed window) */
#define IT_IWDG_WINDOW_WAIT_MS              ( 50u )

/** Relative tolerance of watchdog times (LSI accuracy, register synchronization) [%] */
#define IT_IWDG_TIME_TOL_PCT                ( 20u )

/** Timeout above hardware maximum (4096 * 256 / LSI, approx. 32.8 s) [ms] */
#define IT_IWDG_TIMEOUT_TOO_LONG_MS         ( 40000u )

/** Longest timeout achievable with nominal LSI 32 kHz [ms] */
#define IT_IWDG_TIMEOUT_MAX_MS              ( 32768u )

/** SysTick interval of the reference time base [ms] */
#define IT_IWDG_SYSTICK_INTERVAL_MS         ( 1u )

/** Bound of the wait loop of a reference time: one pass of the loop takes at least one core clock cycle, so
 *  the bound never ends the wait earlier than the time condition of the tests (below 2 s) */
#define IT_IWDG_WAIT_LOOPS                  ( 0xFFFFFFFFu )

/* ============================== MACROS ==================================== */

/** Absolute tolerance of watchdog time [ms] */
#define IT_IWDG_TIME_TOL( time_ms )         ( ( ( time_ms ) * IT_IWDG_TIME_TOL_PCT ) / 100u )

/* ========================== LOCAL VARIABLES =============================== */

/** Reference time since \ref ItIwdg_Restart_RefTime, counted by the SysTick interrupt [ms] */
static volatile iwdg_Time_ms_t  itIwdg_RefTime_ms       = 0u;

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    ItIwdg_Init_RefTime();
}


void tearDown( void )
{
    /* Running watchdog is stopped by system reset after the test case */
}

/* =============================== TESTS ==================================== */

/*----------------------------- State and init -------------------------------*/

/**
 * \brief   Watchdog is inactive after system reset.
 *
 * \details Reads the watchdog state without initialization (system reset done by
 *          the test runner, no hardware watchdog option) and tries to refresh it.
 *
 * \par Expected results
 * - State reads back IWDG_FUNCTION_INACTIVE.
 * - Iwdg_Set_Refresh() returns IWDG_REQUEST_ERROR.
 */
void It_Iwdg_Get_State_AfterSystemReset_Inactive( void )
{
    iwdg_FunctionState_t state = IWDG_FUNCTION_ACTIVE;

    /* Watchdog is stopped by system reset (no hardware watchdog option) */
    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Get_State( &state ) );
    TEST_ASSERT_EQUAL( IWDG_FUNCTION_INACTIVE, state );

    TEST_ASSERT_EQUAL( IWDG_REQUEST_ERROR, Iwdg_Set_Refresh() );
}


/**
 * \brief   Iwdg_Init() with default configuration starts the watchdog.
 *
 * \details Initializes the watchdog with default configuration, reads the state and
 *          the timeout (register update synchronized with LSI clock) and refreshes it.
 *
 * \par Expected results
 * - Iwdg_Init() returns IWDG_REQUEST_OK, state reads back IWDG_FUNCTION_ACTIVE.
 * - Timeout reads back the configured value +- 1 ms.
 * - Iwdg_Set_Refresh() returns IWDG_REQUEST_OK.
 */
void It_Iwdg_Init_DefaultConfig_RunningWithRequestedTimeout( void )
{
    iwdg_Config_t        config;
    iwdg_FunctionState_t state   = IWDG_FUNCTION_INACTIVE;
    iwdg_Time_ms_t       timeout = 0u;

    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Init( &config ) );

    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Get_State( &state ) );
    TEST_ASSERT_EQUAL( IWDG_FUNCTION_ACTIVE, state );

    /* Register update synchronized with LSI clock */
    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Get_Timeout( &timeout ) );
    TEST_ASSERT_UINT32_WITHIN( 1u, config.Timeout, timeout );

    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Set_Refresh() );
}


/**
 * \brief   Iwdg_Init() configures the longest timeout.
 *
 * \details Initializes the watchdog with timeout 32768 ms (prescaler 256, maximal
 *          reload value at nominal LSI 32 kHz) and reads the timeout back.
 *
 * \par Expected results
 * - Iwdg_Init() returns IWDG_REQUEST_OK.
 * - Timeout reads back the configured value +- 1 ms.
 */
void It_Iwdg_Init_MaxTimeout_RunningWithRequestedTimeout( void )
{
    iwdg_Time_ms_t timeout = 0u;

    ItIwdg_Init_Watchdog( IT_IWDG_TIMEOUT_MAX_MS, IWDG_TIME_UNUSED );

    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Get_Timeout( &timeout ) );
    TEST_ASSERT_UINT32_WITHIN( 1u, IT_IWDG_TIMEOUT_MAX_MS, timeout );
}


/**
 * \brief   Iwdg_Init() rejects timeout above the hardware maximum.
 *
 * \details Initializes the watchdog with timeout 40 s (maximum is 4096 * 256 / LSI,
 *          approx. 32.8 s).
 *
 * \par Expected results
 * - Iwdg_Init() returns IWDG_REQUEST_ERROR.
 * - Watchdog is not started (state IWDG_FUNCTION_INACTIVE).
 */
void It_Iwdg_Init_TimeoutNotAchievable_ReturnsErrorNotStarted( void )
{
    iwdg_Config_t        config;
    iwdg_FunctionState_t state = IWDG_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Get_DefaultConfig( &config ) );
    config.Timeout = IT_IWDG_TIMEOUT_TOO_LONG_MS;

    TEST_ASSERT_EQUAL( IWDG_REQUEST_ERROR, Iwdg_Init( &config ) );

    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Get_State( &state ) );
    TEST_ASSERT_EQUAL( IWDG_FUNCTION_INACTIVE, state );
}


/**
 * \brief   Iwdg_Init() rejects window not shorter than timeout.
 *
 * \details Initializes the watchdog with window equal to timeout (100 ms).
 *
 * \par Expected results
 * - Iwdg_Init() returns IWDG_REQUEST_ERROR.
 * - Watchdog is not started (state IWDG_FUNCTION_INACTIVE).
 */
void It_Iwdg_Init_WindowNotShorterThanTimeout_ReturnsErrorNotStarted( void )
{
    iwdg_Config_t        config;
    iwdg_FunctionState_t state = IWDG_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Get_DefaultConfig( &config ) );
    config.Timeout = IT_IWDG_TIMEOUT_MS;
    config.Window  = IT_IWDG_TIMEOUT_MS;

    TEST_ASSERT_EQUAL( IWDG_REQUEST_ERROR, Iwdg_Init( &config ) );

    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Get_State( &state ) );
    TEST_ASSERT_EQUAL( IWDG_FUNCTION_INACTIVE, state );
}


/**
 * \brief   Iwdg_Init() rejects early wakeup (not supported by STM32C0 IWDG).
 *
 * \details Initializes the watchdog with 200 ms timeout and early wakeup 50 ms
 *          before timeout.
 *
 * \par Expected results
 * - Iwdg_Init() returns IWDG_REQUEST_ERROR.
 * - Watchdog is not started (state IWDG_FUNCTION_INACTIVE).
 */
void It_Iwdg_Init_EarlyWakeupUsed_ReturnsErrorNotStarted( void )
{
    iwdg_Config_t        config;
    iwdg_FunctionState_t state = IWDG_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Get_DefaultConfig( &config ) );
    config.Timeout     = IT_IWDG_WINDOW_TIMEOUT_MS;
    config.EarlyWakeup = IT_IWDG_EARLY_WAKEUP_MS;

    TEST_ASSERT_EQUAL( IWDG_REQUEST_ERROR, Iwdg_Init( &config ) );

    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Get_State( &state ) );
    TEST_ASSERT_EQUAL( IWDG_FUNCTION_INACTIVE, state );
}

/*-------------------------------- Timeout -----------------------------------*/

/**
 * \brief   Watchdog without refresh resets the MCU after timeout.
 *
 * \details
 * 1. Stage 0: expects reset, starts the watchdog with 100 ms timeout and waits
 *    without refresh (Iwdg_Task not called) up to 1000 ms.
 * 2. Stage 1 (after reset): checks the reset source.
 *
 * \par Expected results
 * 1. No reset before timeout - tolerance (80 ms), MCU is reset before 1000 ms.
 * 2. Reset source is IWDG, software reset flag is not set.
 */
void It_Iwdg_Init_NoRefresh_ResetsMcuAfterTimeout( void )
{
    const integrationTesting_Stage_t stage = IntegrationTesting_Get_Stage();

    if( 0u == stage )
    {
        TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_ResetSourceClear() );
        IntegrationTesting_Set_ResetExpected();
        ItIwdg_Init_Watchdog( IT_IWDG_TIMEOUT_MS, IWDG_TIME_UNUSED );

        /* No reset before timeout */
        ItIwdg_Wait_Until_ms( IT_IWDG_TIMEOUT_MS - IT_IWDG_TIME_TOL( IT_IWDG_TIMEOUT_MS ), IWDG_FUNCTION_INACTIVE );
        ItIwdg_Wait_Until_ms( IT_IWDG_RESET_WAIT_MS, IWDG_FUNCTION_INACTIVE );

        TEST_FAIL_MESSAGE( "IWDG reset did not occur" );
    }
    else
    {
        ItIwdg_Check_IwdgReset();
    }
}


/**
 * \brief   Reconfiguration of running watchdog applies the new timeout at once.
 *
 * \details
 * 1. Stage 0: expects reset, starts the watchdog with 2000 ms timeout, refreshes it
 *    for 300 ms, then reconfigures it to 100 ms timeout and waits without refresh
 *    up to 1000 ms.
 * 2. Stage 1 (after reset): checks the reset source.
 *
 * \par Expected results
 * 1. Reconfiguration returns IWDG_REQUEST_OK, timeout reads back 100 ms +- 1 ms.
 *    No reset before new timeout - tolerance (80 ms), MCU is reset before 1000 ms
 *    (new prescaler and reload value are loaded to the counter by Iwdg_Init()).
 * 2. Reset source is IWDG, software reset flag is not set.
 */
void It_Iwdg_Init_RunningWatchdog_NewTimeoutApplied( void )
{
    iwdg_Time_ms_t timeout = 0u;

    const integrationTesting_Stage_t stage = IntegrationTesting_Get_Stage();

    if( 0u == stage )
    {
        TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_ResetSourceClear() );
        IntegrationTesting_Set_ResetExpected();
        ItIwdg_Init_Watchdog( IT_IWDG_LONG_TIMEOUT_MS, IWDG_TIME_UNUSED );

        ItIwdg_Wait_Until_ms( IT_IWDG_RECONFIG_TIME_MS, IWDG_FUNCTION_ACTIVE );

        /* Reconfiguration of running watchdog to shorter timeout */
        ItIwdg_Init_Watchdog( IT_IWDG_TIMEOUT_MS, IWDG_TIME_UNUSED );

        TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Get_Timeout( &timeout ) );
        TEST_ASSERT_UINT32_WITHIN( 1u, IT_IWDG_TIMEOUT_MS, timeout );

        /* No reset before new timeout */
        ItIwdg_Wait_Until_ms( IT_IWDG_TIMEOUT_MS - IT_IWDG_TIME_TOL( IT_IWDG_TIMEOUT_MS ), IWDG_FUNCTION_INACTIVE );
        ItIwdg_Wait_Until_ms( IT_IWDG_RESET_WAIT_MS, IWDG_FUNCTION_INACTIVE );

        TEST_FAIL_MESSAGE( "IWDG reset did not occur" );
    }
    else
    {
        ItIwdg_Check_IwdgReset();
    }
}


/**
 * \brief   Periodic Iwdg_Task() keeps the MCU running.
 *
 * \details Starts the watchdog with 100 ms timeout and calls Iwdg_Task() continuously
 *          during 5 timeouts (500 ms).
 *
 * \par Expected results
 * - No reset of the MCU, Iwdg_Set_Refresh() returns IWDG_REQUEST_OK at the end.
 */
void It_Iwdg_Task_PeriodicCall_NoResetAfterTimeout( void )
{
    ItIwdg_Init_Watchdog( IT_IWDG_TIMEOUT_MS, IWDG_TIME_UNUSED );

    /* Automatic refresh by Iwdg_Task during 5 timeouts */
    ItIwdg_Wait_Until_ms( IT_IWDG_RUN_TIME_MS, IWDG_FUNCTION_ACTIVE );

    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Set_Refresh() );
}


/**
 * \brief   Periodic Iwdg_Set_Refresh() keeps the MCU running.
 *
 * \details Starts the watchdog with 100 ms timeout, Iwdg_Task() is not called. The
 *          watchdog is refreshed manually every 50 ms during 5 timeouts (500 ms).
 *
 * \par Expected results
 * - No reset of the MCU, every Iwdg_Set_Refresh() returns IWDG_REQUEST_OK.
 */
void It_Iwdg_Set_Refresh_PeriodicCall_NoResetAfterTimeout( void )
{
    iwdg_Time_ms_t refreshTime = 0u;

    ItIwdg_Init_Watchdog( IT_IWDG_TIMEOUT_MS, IWDG_TIME_UNUSED );

    /* Manual refresh every half of timeout during 5 timeouts */
    for( uint32_t refreshIdx = 0u; IT_IWDG_REFRESH_CNT > refreshIdx; refreshIdx++ )
    {
        refreshTime += IT_IWDG_REFRESH_PERIOD_MS;
        ItIwdg_Wait_Until_ms( refreshTime, IWDG_FUNCTION_INACTIVE );

        TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Set_Refresh() );
    }
}


/**
 * \brief   Iwdg_Deinit() stops automatic refresh, running watchdog resets the MCU.
 *
 * \details
 * 1. Stage 0: expects reset, starts the watchdog with 100 ms timeout, deinitializes
 *    the module and calls Iwdg_Task() continuously up to 1000 ms.
 * 2. Stage 1 (after reset): checks the reset source.
 *
 * \par Expected results
 * 1. Iwdg_Deinit() returns IWDG_REQUEST_OK, Iwdg_Task() does not refresh the watchdog
 *    (hardware watchdog cannot be stopped) - MCU is reset before 1000 ms.
 * 2. Reset source is IWDG, software reset flag is not set.
 */
void It_Iwdg_Deinit_AutoRefreshStopped_ResetsMcu( void )
{
    const integrationTesting_Stage_t stage = IntegrationTesting_Get_Stage();

    if( 0u == stage )
    {
        TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_ResetSourceClear() );
        IntegrationTesting_Set_ResetExpected();
        ItIwdg_Init_Watchdog( IT_IWDG_TIMEOUT_MS, IWDG_TIME_UNUSED );

        TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Deinit() );

        /* Iwdg_Task does not refresh after Deinit, watchdog keeps running */
        ItIwdg_Wait_Until_ms( IT_IWDG_RESET_WAIT_MS, IWDG_FUNCTION_ACTIVE );

        TEST_FAIL_MESSAGE( "IWDG reset did not occur" );
    }
    else
    {
        ItIwdg_Check_IwdgReset();
    }
}

/*--------------------------------- Window -----------------------------------*/

/**
 * \brief   Refresh before the window resets the MCU.
 *
 * \details
 * 1. Stage 0: expects reset, starts the watchdog with 200 ms timeout and 100 ms
 *    window (refresh allowed only in the last 100 ms), refreshes it immediately and
 *    waits 50 ms without refresh.
 * 2. Stage 1 (after reset): checks the reset source.
 *
 * \par Expected results
 * 1. Window violation resets the MCU immediately (before 50 ms).
 * 2. Reset source is IWDG, software reset flag is not set.
 */
void It_Iwdg_Set_Refresh_BeforeWindow_ResetsMcu( void )
{
    const integrationTesting_Stage_t stage = IntegrationTesting_Get_Stage();

    if( 0u == stage )
    {
        TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_ResetSourceClear() );
        IntegrationTesting_Set_ResetExpected();

        /* Refresh allowed only in the last 100 ms of 200 ms timeout */
        ItIwdg_Init_Watchdog( IT_IWDG_WINDOW_TIMEOUT_MS, IT_IWDG_TIMEOUT_MS );

        (void)Iwdg_Set_Refresh();
        ItIwdg_Wait_Until_ms( IT_IWDG_WINDOW_WAIT_MS, IWDG_FUNCTION_INACTIVE );

        TEST_FAIL_MESSAGE( "IWDG window violation reset did not occur" );
    }
    else
    {
        ItIwdg_Check_IwdgReset();
    }
}


/**
 * \brief   Refresh inside the window keeps the MCU running.
 *
 * \details Starts the watchdog with 200 ms timeout and 100 ms window, Iwdg_Task() is
 *          called continuously (no automatic refresh with window). The watchdog is
 *          refreshed manually at 150 ms, 300 ms and 450 ms (middle of the window).
 *
 * \par Expected results
 * - No reset of the MCU, every Iwdg_Set_Refresh() returns IWDG_REQUEST_OK.
 */
void It_Iwdg_Set_Refresh_InsideWindow_NoReset( void )
{
    /* Refresh allowed only in the last 100 ms of 200 ms timeout */
    ItIwdg_Init_Watchdog( IT_IWDG_WINDOW_TIMEOUT_MS, IT_IWDG_TIMEOUT_MS );

    /* Refresh in the middle of the window (150 ms after the previous refresh) */
    for( uint32_t refreshIdx = 1u; IT_IWDG_WINDOW_REFRESH_CNT >= refreshIdx; refreshIdx++ )
    {
        ItIwdg_Wait_Until_ms( refreshIdx * IT_IWDG_WINDOW_REFRESH_MS, IWDG_FUNCTION_ACTIVE );
        TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Set_Refresh() );
    }
}


/**
 * \brief   Window does not reset the MCU without refresh before timeout.
 *
 * \details
 * 1. Stage 0: expects reset, starts the watchdog with 200 ms timeout and 100 ms
 *    window, Iwdg_Task() is called continuously up to 1000 ms (no automatic refresh
 *    with window).
 * 2. Stage 1 (after reset): checks the reset source.
 *
 * \par Expected results
 * 1. No reset before timeout - tolerance (160 ms) - the window write in Iwdg_Init()
 *    is not a window violation, MCU is reset by timeout before 1000 ms.
 * 2. Reset source is IWDG, software reset flag is not set.
 */
void It_Iwdg_Task_WithWindow_ResetsMcuAfterTimeout( void )
{
    const integrationTesting_Stage_t stage = IntegrationTesting_Get_Stage();

    if( 0u == stage )
    {
        TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_ResetSourceClear() );
        IntegrationTesting_Set_ResetExpected();
        ItIwdg_Init_Watchdog( IT_IWDG_WINDOW_TIMEOUT_MS, IT_IWDG_TIMEOUT_MS );

        /* No reset before timeout, Iwdg_Task does not refresh with window */
        ItIwdg_Wait_Until_ms( IT_IWDG_WINDOW_TIMEOUT_MS - IT_IWDG_TIME_TOL( IT_IWDG_WINDOW_TIMEOUT_MS ),
                              IWDG_FUNCTION_ACTIVE );
        ItIwdg_Wait_Until_ms( IT_IWDG_RESET_WAIT_MS, IWDG_FUNCTION_ACTIVE );

        TEST_FAIL_MESSAGE( "IWDG reset did not occur" );
    }
    else
    {
        ItIwdg_Check_IwdgReset();
    }
}


/**
 * \brief   Reconfiguration without window disables the window of running watchdog.
 *
 * \details Starts the watchdog with 200 ms timeout and 100 ms window, reconfigures it
 *          at once to 100 ms timeout without window, refreshes it immediately and then
 *          calls Iwdg_Task() continuously during 5 timeouts (500 ms).
 *
 * \par Expected results
 * - Reconfiguration returns IWDG_REQUEST_OK, immediate refresh is not a window
 *   violation (window disabled), no reset of the MCU.
 */
void It_Iwdg_Init_WindowThenNoWindow_WindowDisabled( void )
{
    ItIwdg_Init_Watchdog( IT_IWDG_WINDOW_TIMEOUT_MS, IT_IWDG_TIMEOUT_MS );

    /* Reconfiguration without window */
    ItIwdg_Init_Watchdog( IT_IWDG_TIMEOUT_MS, IWDG_TIME_UNUSED );

    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Set_Refresh() );

    /* Automatic refresh by Iwdg_Task during 5 timeouts */
    ItIwdg_Wait_Until_ms( IT_IWDG_RUN_TIME_MS, IWDG_FUNCTION_ACTIVE );

    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Set_Refresh() );
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Initializes and starts reference time base (SysTick interrupt every 1 ms).
 */
static void ItIwdg_Init_RefTime( void )
{
    itIwdg_RefTime_ms = 0u;

    TEST_ASSERT_EQUAL( NVIC_REQUEST_OK, Nvic_Set_CoreIrq_Handler( NVIC_CORE_IRQ_SYSTICK, ItIwdg_SysTickHandler ) );
    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_SysTickInterval( IT_IWDG_SYSTICK_INTERVAL_MS ) );
}


/**
 * \brief SysTick handler - counts the reference time.
 */
static void ItIwdg_SysTickHandler( void )
{
    itIwdg_RefTime_ms++;
}


/**
 * \brief Restarts reference time (time 0).
 */
static void ItIwdg_Restart_RefTime( void )
{
    itIwdg_RefTime_ms = 0u;
}


/**
 * \brief Returns reference time since \ref ItIwdg_Restart_RefTime.
 *
 * \note  Resolution is one SysTick period (1 ms), the tests check times of 100 ms and more.
 *
 * \return Reference time [ms]
 */
static iwdg_Time_ms_t ItIwdg_Get_Time_ms( void )
{
    return ( itIwdg_RefTime_ms );
}


/**
 * \brief Waits until reference time is reached.
 *
 * \param time_ms   [in]: Reference time [ms]
 * \param taskState [in]: \ref IWDG_FUNCTION_ACTIVE - \ref Iwdg_Task is called during waiting
 */
static void ItIwdg_Wait_Until_ms( iwdg_Time_ms_t time_ms, iwdg_FunctionState_t taskState )
{
    iwdg_Time_ms_t actTime_ms = ItIwdg_Get_Time_ms();

    for( uint32_t loopIdx = 0u;
         ( IT_IWDG_WAIT_LOOPS > loopIdx    ) &&
         ( time_ms            > actTime_ms );
         loopIdx++ )
    {
        if( IWDG_FUNCTION_ACTIVE == taskState )
        {
            Iwdg_Task();
        }
        else
        {
            /* Watchdog is not refreshed */
        }

        actTime_ms = ItIwdg_Get_Time_ms();
    }
}


/**
 * \brief Initializes watchdog and restarts reference time (time 0 = watchdog start).
 *
 * \param timeout [in]: Watchdog timeout [ms]
 * \param window  [in]: Window [ms] or \ref IWDG_TIME_UNUSED
 */
static void ItIwdg_Init_Watchdog( iwdg_Time_ms_t timeout, iwdg_Time_ms_t window )
{
    iwdg_Config_t config;

    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Get_DefaultConfig( &config ) );
    config.Timeout = timeout;
    config.Window  = window;

    ItIwdg_Restart_RefTime();
    TEST_ASSERT_EQUAL( IWDG_REQUEST_OK, Iwdg_Init( &config ) );
}


/**
 * \brief Checks that the last reset was caused by the watchdog only.
 */
static void ItIwdg_Check_IwdgReset( void )
{
    rcc_FlagState_t iwdgReset = RCC_FLAG_INACTIVE;
    rcc_FlagState_t swReset   = RCC_FLAG_ACTIVE;

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_ResetSource( RCC_RESET_SRC_IWDG, &iwdgReset ) );
    TEST_ASSERT_EQUAL_MESSAGE( RCC_FLAG_ACTIVE, iwdgReset, "Reset source is not IWDG" );

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_ResetSource( RCC_RESET_SRC_SW, &swReset ) );
    TEST_ASSERT_EQUAL( RCC_FLAG_INACTIVE, swReset );
}
