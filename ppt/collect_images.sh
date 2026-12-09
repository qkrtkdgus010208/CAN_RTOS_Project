#!/bin/sh
# docs/의 원본 이미지를 슬라이드 순서 이름으로 ppt/images/에 복사합니다.
# 그림을 다시 만든 뒤(docs/presentation/make_assets.py 등) 이 스크립트를 실행하세요.
set -e
cd "$(dirname "$0")/.."
P=docs/presentation; E=docs/experiment/figures; O=ppt/images
rm -rf "$O"; mkdir -p "$O"
cp $P/diagrams/d02_architecture.png        $O/01_시스템_구조도.png
cp $P/tables/t01_rtos_tasks.png            $O/02_RTOS_Task_구성.png
cp $P/tables/t02_rtos_config.png           $O/03_RTOS_스케줄러_설정.png
cp $P/code/c01_rtos_startup.png            $O/04_코드_부팅과_Task_생성.png
cp $P/code/c02_isr_to_queue.png            $O/05_코드_ISR에서_큐로.png
cp $P/code/c03_periodic_task.png           $O/06_코드_50Hz_제어_Task.png
cp $P/tables/t03_can_messages.png          $O/07_CAN_메시지_표.png
cp $P/tables/t04_can_layout.png            $O/08a_CAN_바이트_배치.png
cp $P/code/c05_can_message.png             $O/08b_코드_CAN_메시지_송신.png
cp $P/tables/t08_can_signals.png           $O/08c_CAN_신호_정의.png
cp $P/code/c04_can_init.png                $O/09a_코드_CAN_비트_타이밍.png
cp $P/tables/t07_bus_load.png              $O/09b_CAN_버스_부하.png
cp $P/diagrams/d01_fsm.png                 $O/10a_FSM_상태_전이도.png
cp $P/tables/t05_fsm_states.png            $O/10b_FSM_상태별_동작.png
cp $P/code/c06_fsm.png                     $O/11_코드_FSM.png
cp $P/tables/t06_safety_layers.png         $O/12a_안전_계층.png
cp $P/code/c08_safety_stop.png             $O/12b_코드_정지_경로.png
cp $E/01_openloop_first_drive.png          $O/13_개루프_문제_첫_주행.png
cp $P/code/c07_pi_control.png              $O/14_코드_PI_제어.png
cp $E/02_pi_before_fix_8V.png              $O/15a_PI_개선_전.png
cp $E/03_open_vs_pi_8V_before_grease.png   $O/15b_PI_개선_후_8V.png
cp $E/07_series_summary.png                $O/16_조건별_개루프_vs_PI_요약.png
cp $E/05_open_vs_pi_8V_after_grease.png    $O/17a_그리스_후_개루프_출발_실패.png
cp $E/09_table_grease_9V_open_loop.png     $O/17b_표_그리스_전후_개루프_9V.png
cp $E/10_table_grease_9V_PI.png            $O/17c_표_그리스_전후_PI_9V.png
cp $E/04_open_vs_pi_9V_before_grease.png   $O/부록_9V_그리스_전.png
cp $E/06_open_vs_pi_9V_after_grease.png    $O/부록_9V_그리스_후.png
cp $E/08_grease_effect_9V_open_loop.png    $O/부록_그리스_효과_9V_개루프.png
cp $E/11_table_grease_8V_PI.png            $O/부록_표_그리스_전후_PI_8V.png
ls "$O" | wc -l
