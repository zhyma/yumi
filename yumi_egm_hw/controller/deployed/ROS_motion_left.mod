MODULE ROS_motion_left

! Software License Agreement (BSD License)
!
! Copyright (c) 2012, Edward Venator, Case Western Reserve University
! Copyright (c) 2012, Jeremy Zoss, Southwest Research Institute
! All rights reserved.
!
! Redistribution and use in source and binary forms, with or without modification,
! are permitted provided that the following conditions are met:
!
!   Redistributions of source code must retain the above copyright notice, this
!       list of conditions and the following disclaimer.
!   Redistributions in binary form must reproduce the above copyright notice, this
!       list of conditions and the following disclaimer in the documentation
!       and/or other materials provided with the distribution.
!   Neither the name of the Case Western Reserve University nor the names of its contributors
!       may be used to endorse or promote products derived from this software without
!       specific prior written permission.
!
! THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY
! EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
! OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT
! SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
! INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
! TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
! BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
! CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY
! WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

LOCAL CONST zonedata DEFAULT_CORNER_DIST := z10;
LOCAL VAR ROS_msg_joint_data local_target;
LOCAL VAR intnum intr_new_target;

    LOCAL VAR egmident yumi_egm_id;
    LOCAL VAR jointtarget initial_joints;
    LOCAL CONST egm_minmax convergence := [-0.1,0.1];

    ! Shared PERS in T_ROB_R, T_ROB_L and ROS_StateServer, in that order.
    ! Only a task-local snapshot is used after the last synchronization.
    PERS tasks yumiTasks{3} := [["T_ROB_R"],["T_ROB_L"],["ROS_StateServer"]];
    PERS num yumiRequest := 0;
    PERS num yumiAck{3} := [0,0,0];
    VAR syncident yumiCleared;
    VAR syncident yumiReady;
    VAR syncident yumiChosen;
    VAR syncident yumiChecked;
    LOCAL CONST num yumiTCP := 1;
    LOCAL CONST num yumiEGM := 2;
    LOCAL CONST num yumiWin := 3;

    ! One-shot continuation across ExitCycle. A PP reset clears this VAR.
    LOCAL VAR num yumiBootMode := 0;
    LOCAL VAR syncident yumiBootReady;
    LOCAL VAR syncident yumiBootDone;
    ! Retain TCP mode across the legacy reconnection ExitCycle.
    LOCAL VAR bool yumiTcpCycle := FALSE;
    PERS num yumiFault := 0;
    LOCAL VAR intnum yumiTick;

    LOCAL PROC yumiTrip(num code)
        IF yumiFault = 0 THEN
            yumiFault := code;
        ENDIF
        ! Stop even if the peer that first latched the fault has failed.
        SystemStopAction \StopBlock;
        yumiHold;
    ENDPROC

    LOCAL TRAP yumiMonitor
        IF yumiFault <> 0 THEN
            yumiTrip yumiFault;
        ENDIF
        IF NOT (TaskIsExecuting("T_ROB_L") AND TaskIsExecuting("T_ROB_R")
           AND TaskIsExecuting("ROS_StateServer")) THEN
            yumiTrip 5;
        ENDIF
    ERROR
        yumiTrip 6;
    ENDTRAP

    LOCAL PROC yumiWatchEGM()
        IDelete yumiTick;
        CONNECT yumiTick WITH yumiMonitor;
        ITimer 0.1,yumiTick;
    ERROR
        yumiTrip 6;
    ENDPROC
    LOCAL PROC yumiHold()
        ! Pressing Start alone must never fall through to a motion routine.
        WHILE TRUE DO
            Stop;
        ENDWHILE
    ENDPROC

    LOCAL PROC yumiSelect(VAR num selected)
        selected := 0;
        ! Clear even absent peers' votes. WaitSyncTask alone can skip a task
        ! deselected before startup. All writes in this phase are identical.
        yumiRequest := 0;
        yumiAck := [0,0,0];
        WaitSyncTask yumiCleared,yumiTasks\TimeOut:=10;
        yumiAck{2} := -1;
        WaitSyncTask yumiReady,yumiTasks\TimeOut:=10;

        WaitSyncTask yumiChosen,yumiTasks\TimeOut:=165;
        selected := yumiRequest;
        yumiAck{2} := selected;
        WaitSyncTask yumiChecked,yumiTasks\TimeOut:=10;
        IF (selected <> yumiTCP AND selected <> yumiEGM AND selected <> yumiWin) OR
           (yumiAck{1} <> selected OR yumiAck{2} <> selected OR yumiAck{3} <> selected) THEN
            TPWrite "No arm mode. Check all 3 tasks and reset PP to Main.";
            yumiHold;
        ENDIF
    ERROR
        TPWrite "YuMi selection fault. Stop and reset all 3 tasks.";
        RAISE;
    ENDPROC

    PROC main_left()
        VAR num selected;
        IF yumiBootMode <> 0 THEN
            selected := yumiBootMode;
            yumiBootMode := 0;
            yumiAck{2} := selected;
            WaitSyncTask yumiBootDone,yumiTasks\TimeOut:=10;
            IF (selected <> yumiEGM AND selected <> yumiWin) OR
               (yumiAck{1} <> selected OR yumiAck{2} <> selected OR yumiAck{3} <> selected) OR
               (NOT (TaskIsExecuting("T_ROB_L") AND TaskIsExecuting("T_ROB_R")
               AND TaskIsExecuting("ROS_StateServer"))) THEN
                yumiHold;
            ENDIF
            yumiWatchEGM;
            yumiRunEGM selected;
            yumiHold;
        ELSEIF NOT yumiTcpCycle THEN
            ! A PP reset can leave a previous EGM process connected.
            EGMReset yumi_egm_id;
            yumiSelect selected;
            IF selected = yumiTCP THEN
                yumiTcpCycle := TRUE;
            ELSEIF selected = yumiEGM OR selected = yumiWin THEN
                ! Allocate and release an EGM process before the cycle boundary.
                EGMGetId yumi_egm_id;
                EGMReset yumi_egm_id;
                WaitSyncTask yumiBootReady,yumiTasks\TimeOut:=10;
                ! All three tasks have finished validating the menu votes.
                yumiAck{2} := -selected;
                yumiBootMode := selected;
                ExitCycle;
                yumiHold;
            ELSE
                yumiHold;
            ENDIF
        ENDIF
        yumiRunTCP;
    ENDPROC

    LOCAL PROC yumiRunEGM(num selected)
        ! Establish a fine point at the current pose; no fixed home target.
        initial_joints := CJointT();
        MoveAbsJ initial_joints,v10,fine,tool0;
        WHILE TRUE DO
            yumiJointSession selected;
            ! Only a recoverable UDP loss returns here. No MoveAbsJ replay.
            EGMReset yumi_egm_id;
            WaitTime 1;
        ENDWHILE
    ERROR
        yumiTrip 4;
    ENDPROC

    LOCAL PROC yumiJointSession(num selected)
        EGMGetId yumi_egm_id;
        IF selected = yumiEGM THEN
            EGMSetupUC ROB_L,yumi_egm_id,"default","YUMI_EGM_L"\Joint\CommTimeout:=0.1;
        ELSEIF selected = yumiWin THEN
            EGMSetupUC ROB_L,yumi_egm_id,"default","YUMI_WIN_L"\Joint\CommTimeout:=0.1;
        ELSE
            yumiTrip 7;
            RETURN;
        ENDIF
        EGMActJoint yumi_egm_id\Tool:=tool0
            \J1:=convergence\J2:=convergence\J3:=convergence
            \J4:=convergence\J5:=convergence\J6:=convergence\J7:=convergence
            \LpFilter:=10\SampleRate:=4\MaxSpeedDeviation:=10;
        ! Synchronous run. A new session must begin with measured positions.
        EGMRunJoint yumi_egm_id,EGM_STOP_HOLD\J1\J2\J3\J4\J5\J6\J7
            \CondTime:=3600\RampInTime:=0.5\RampOutTime:=0.5\PosCorrGain:=1;
        EGMReset yumi_egm_id;
        yumiTrip 8;
    ERROR
        IF ERRNO = ERR_UDPUC_COMM THEN
            RETURN;
        ENDIF
        RAISE;
    ENDPROC

LOCAL PROC yumiRunTCP()
    VAR jointtarget target;
    VAR jointtarget prev_target;
    VAR bool first_target := TRUE;
    VAR speeddata move_speed := v100;  ! default speed
    VAR zonedata stop_mode;
    VAR bool skip_move;
    VAR clock clk;
    VAR num now;
    VAR num prev;
    VAR num local_cycle_time;
    VAR bool wasPosition := FALSE;
    VAR bool has_target := FALSE;
    VAR bool discard_pending_target := TRUE;
    
    ! Starting this procedure from the beginning must not resume an old motion path.
    clear_path;
    target := CJointT();
    prev_target := target;

    ClkReset clk;
    ClkStart clk;

    prev := ClkRead(clk, \HighRes);
    now := ClkRead(clk, \HighRes);
    
    ! Set up interrupt to watch for new trajectory
    !IDelete intr_new_target;    ! clear interrupt handler, in case restarted with ExitCycle
    !CONNECT intr_new_target WITH new_target_handler;
    !IPers ROS_joint_target_left_lock, intr_new_target;

    WHILE true DO
        ! Check for an updated setpoint. 
        IF (TestAndSet(ROS_joint_target_left_lock)) THEN ! mutex acquired, we can change the target
            IF (discard_pending_target) THEN
                ! Discard a target flag that may have survived the previous program run.
                ROS_new_joint_target_left := FALSE;
                discard_pending_target := FALSE;
            ELSEIF (ROS_new_joint_target_left) THEN          ! a new setpoint is available
                local_target := next_joint_target;            ! copy to local var
                has_target := TRUE;
                ROS_new_joint_target_left := FALSE;
            ENDIF
            ROS_joint_target_left_lock := FALSE;        ! release data-lock
        ENDIF

        IF (has_target) THEN
        !track setpoint position / velocity
        IF (local_target.mode=JOINT_POSITION) THEN
            target.robax:=local_target.joints_left.robax;
            target.extax.eax_a:=local_target.joints_left.extax.eax_a;
            wasPosition:=TRUE;
        ELSE
            IF (wasPosition) THEN
                prev_target :=CJointT();            
                wasPosition := FALSE;
            ENDIF
            !calculate next target from desired velocity
            now := ClkRead(clk, \HighRes);
            local_cycle_time := now - prev;
            target := compute_target(prev_target,local_target.joints_left,cycle_time);
            prev_target := target;
        ENDIF
                
        !check if we are too close to the target
        IF (NOT is_near(target,0.0001)) THEN
            !no, so we can move with a smoothing zone
            stop_mode:=DEFAULT_CORNER_DIST;                     
        ELSE
            !yes, we have to move with stoping
            stop_mode:=fine;        
        ENDIF
        prev := ClkRead(clk, \HighRes);
        MoveAbsJ target,move_speed,\T:=cycle_time,stop_mode,tool0;
        ELSE
            ! Do not execute the module-level local_target until a fresh target is received.
            WaitTime cycle_time;
        ENDIF

    ENDWHILE
ERROR
    ErrWrite \W, "Motion Error", "Error executing motion.  Aborting trajectory.";
    abort_trajectory;
ENDPROC


LOCAL FUNC jointtarget compute_target(jointtarget current, jointtarget vel, num cycle)
    VAR jointtarget ret;
    ret.robax.rax_1 := current.robax.rax_1 + vel.robax.rax_1*cycle;
    ret.robax.rax_2 := current.robax.rax_2 + vel.robax.rax_2*cycle;
    ret.robax.rax_3 := current.robax.rax_3 + vel.robax.rax_3*cycle;
    ret.robax.rax_4 := current.robax.rax_4 + vel.robax.rax_4*cycle;
    ret.robax.rax_5 := current.robax.rax_5 + vel.robax.rax_5*cycle;
    ret.robax.rax_6 := current.robax.rax_6 + vel.robax.rax_6*cycle;
    ret.extax.eax_a := current.extax.eax_a + vel.extax.eax_a*cycle;
    RETURN ret;
ENDFUNC

!LOCAL PROC init_target()
!    clear_path;                    ! cancel any active motions

!    WaitTestAndSet ROS_joint_target_left_lock;  ! acquire data-lock
!    local_target := next_joint_target;            ! copy to local var
!    ROS_new_joint_target_left := FALSE;         
!    ROS_joint_target_left_lock := FALSE;        ! release data-lock
!ENDPROC

LOCAL FUNC bool is_near(jointtarget target, num tol)
    VAR jointtarget curr_jnt;
    
    curr_jnt := CJointT();
    
    RETURN ( ABS(curr_jnt.robax.rax_1 - target.robax.rax_1) < tol )
       AND ( ABS(curr_jnt.robax.rax_2 - target.robax.rax_2) < tol )
       AND ( ABS(curr_jnt.robax.rax_3 - target.robax.rax_3) < tol )
       AND ( ABS(curr_jnt.robax.rax_4 - target.robax.rax_4) < tol )
       AND ( ABS(curr_jnt.robax.rax_5 - target.robax.rax_5) < tol )
       AND ( ABS(curr_jnt.robax.rax_6 - target.robax.rax_6) < tol )
       AND ( ABS(curr_jnt.extax.eax_a - target.extax.eax_a) < tol );
ENDFUNC

LOCAL PROC abort_trajectory()
    clear_path;
    ExitCycle;  ! restart program
ENDPROC

LOCAL PROC clear_path()
    IF ( NOT (IsStopMoveAct(\FromMoveTask) OR IsStopMoveAct(\FromNonMoveTask)) )
        StopMove;          ! stop any active motions
    ClearPath;             ! clear queued motion commands
    StartMove;             ! re-enable motions
ENDPROC

!LOCAL TRAP new_target_handler
!    IF (NOT ROS_new_trajectory) RETURN;
    
!    abort_trajectory;
!ENDTRAP

ENDMODULE
