MODULE ROS_stateServer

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

LOCAL CONST num server_port := 11002;
LOCAL CONST num update_rate := 0.010;  ! broadcast rate (sec)

LOCAL VAR socketdev server_socket;
LOCAL VAR socketdev client_socket;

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
        yumiAck{3} := -1;
        WaitSyncTask yumiReady,yumiTasks\TimeOut:=10;
        ! Only the server rearms after the participants have synchronized.
        yumiPrompt selected;
        IF selected = yumiTCP OR selected = yumiEGM OR selected = yumiWin THEN
            yumiFault := 0;
        ENDIF
        WaitSyncTask yumiChosen,yumiTasks\TimeOut:=165;

        yumiAck{3} := selected;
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

    LOCAL PROC yumiPrompt(VAR num selected)
        VAR num answer;
        VAR num host;
        VAR errnum reason;
        ! Negative votes mean all three tasks reached this startup.
        IF yumiAck{1} = -1 AND yumiAck{2} = -1 AND yumiAck{3} = -1 THEN
            answer := 0;
            reason := 0;
            TPReadFK answer,"YuMi arms: select control (60s)",
                "RWS/TCP","EGM",stEmpty,stEmpty,"Cancel"\MaxTime:=60\BreakFlag:=reason;
            IF reason = 0 AND answer = yumiTCP THEN
                selected := yumiTCP;
            ELSEIF reason = 0 AND answer = yumiEGM THEN
                host := UINumEntry(\Header:="EGM host: 192.168.125.x"
                    \Message:="Last octet: 202 Ubuntu, 5 Windows, 0 cancel"
                    \InitValue:=202\MinValue:=0\MaxValue:=254\AsInteger
                    \MaxTime:=60\BreakFlag:=reason);
                IF reason = 0 AND (host = 202 OR host = 5) THEN
                    answer := 0;
                    TPReadFK answer,"EGM to 192.168.125."+NumToStr(host,0)+"? (30s)",
                        "Confirm",stEmpty,stEmpty,stEmpty,"Cancel"\MaxTime:=30\BreakFlag:=reason;
                    IF reason = 0 AND answer = 1 THEN
                        IF host = 202 THEN
                            selected := yumiEGM;
                        ELSEIF host = 5 THEN
                            selected := yumiWin;
                        ENDIF
                    ENDIF
                ELSE
                    TPWrite "EGM address cancelled, timed out or not configured.";
                ENDIF
            ENDIF
        ENDIF
        yumiRequest := selected;
    ENDPROC

    PROC main()
        VAR num selected;
        IF yumiBootMode <> 0 THEN
            selected := yumiBootMode;
            yumiBootMode := 0;
            yumiAck{3} := selected;
            WaitSyncTask yumiBootDone,yumiTasks\TimeOut:=10;
            IF (selected <> yumiEGM AND selected <> yumiWin) OR
               (yumiAck{1} <> selected OR yumiAck{2} <> selected OR yumiAck{3} <> selected) OR
               (NOT (TaskIsExecuting("T_ROB_L") AND TaskIsExecuting("T_ROB_R")
               AND TaskIsExecuting("ROS_StateServer"))) THEN
                yumiHold;
            ENDIF
            yumiWatchEGM;
            TPWrite "EGM selected. TCP server idle.";
            WHILE TRUE DO
                WaitTime 1;
            ENDWHILE
            yumiHold;
        ELSEIF NOT yumiTcpCycle THEN
            IF SocketGetStatus(client_socket) <> SOCKET_CLOSED THEN
                SocketClose client_socket;
            ENDIF
            IF SocketGetStatus(server_socket) <> SOCKET_CLOSED THEN
                SocketClose server_socket;
            ENDIF
            yumiSelect selected;
            IF selected = yumiTCP THEN
                yumiTcpCycle := TRUE;
            ELSEIF selected = yumiEGM OR selected = yumiWin THEN
                WaitSyncTask yumiBootReady,yumiTasks\TimeOut:=10;
                ! All three tasks have finished validating the menu votes.
                yumiAck{3} := -selected;
                yumiBootMode := selected;
                ExitCycle;
                yumiHold;
            ELSE
                yumiHold;
            ENDIF
        ENDIF
        yumiRunTCP;
    ENDPROC

LOCAL PROC yumiRunTCP()

    TPWrite "StateServer: Waiting for connection.";
	ROS_init_socket server_socket, server_port;
    ROS_wait_for_client server_socket, client_socket;
    
	WHILE (TRUE) DO
		send_joints;
		!WaitTime update_rate;
    ENDWHILE

ERROR (ERR_SOCK_TIMEOUT, ERR_SOCK_CLOSED)
	IF (ERRNO=ERR_SOCK_TIMEOUT) OR (ERRNO=ERR_SOCK_CLOSED) THEN
        SkipWarn;  ! TBD: include this error data in the message logged below?
        ErrWrite \W, "ROS StateServer disconnect", "Connection lost.  Waiting for new connection.";
        ExitCycle;  ! restart program
	ELSE
		TRYNEXT;
	ENDIF
UNDO
ENDPROC

LOCAL PROC send_joints()
	VAR ROS_msg_joint_data message;
    VAR ROS_msg_joint_data target;
	! VAR jointtarget joints;
	
    ! get current joint position (degrees)
	message.joints_left := CJointT(\TaskName:="T_ROB_L");
    message.joints_right := CJointT(\TaskName:="T_ROB_R");
    
    ! create message
    message.header := [ROS_MSG_TYPE_JOINT, ROS_COM_TYPE_TOPIC, ROS_REPLY_TYPE_INVALID];
    message.sequence_id := 0;
         
    ! send message to client
    ROS_send_msg_joint_data client_socket, message;

    ! recv message from client
    ROS_receive_msg_joint_data client_socket, target;
    WaitTestAndSet ROS_joint_target_left_lock;
    WaitTestAndSet ROS_joint_target_right_lock;
    next_joint_target := target;

    ROS_new_joint_target_left := TRUE;
    ROS_new_joint_target_right := TRUE;
    ROS_joint_target_right_lock := FALSE; !release lock
    ROS_joint_target_left_lock := FALSE; !release lock
ERROR
    RAISE;  ! raise errors to calling code
ENDPROC


ENDMODULE
