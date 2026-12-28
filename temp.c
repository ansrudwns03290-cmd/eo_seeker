TickType_t last_wake;
/* TODO(직접): last_wake 초기화 */
last_wake = xTaskGetTickCount();
for (;;)
{
    /* TODO(직접) ① 주기 대기 */
    vTaskDelayUntil(&last_wake, kPeriod);
    
    /* TODO(직접) ② CTRL_TICK 토글 */
    ...
}