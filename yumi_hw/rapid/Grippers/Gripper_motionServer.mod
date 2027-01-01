MODULE ROS_motionServer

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

LOCAL CONST num server_port := 13000;

LOCAL VAR socketdev server_socket;
LOCAL VAR socketdev client_socket;


! 8010: one hand per frame, signed tenths of a newton.
! Internal slots: 0 idle, 1000 unavailable, 201 stop, +/-1..200 grip.
PERS num ygOrderL := 1000;
PERS num ygOrderR := 1000;
LOCAL CONST num offline := 1000;
LOCAL CONST num releaseCmd := 201;

LOCAL PROC DispatchOrder(PERS num slot, num effort)
    VAR bool expired;
    ! Do not overwrite a grip with the following stop or another action.
    WaitUntil slot = 0 OR slot = offline, \MaxTime:=6, \TimeFlag:=expired, \PollRate:=0.01;
    IF expired OR slot <> 0 THEN
        ErrWrite \W, "Gripper unavailable", "Discarded request. Check gripper task.";
        RETURN;
    ENDIF
    IF effort = 0 THEN
        slot := releaseCmd;
    ELSE
        slot := effort;
    ENDIF
ENDPROC

LOCAL PROC ReadAction(VAR bool valid)
    VAR rawbytes buf;
    VAR num count;
    VAR num size;
    VAR num msgType;
    VAR num commType;
    VAR num replyCode;
    VAR num side;
    VAR num effort;

    valid := FALSE;
    SocketReceive client_socket, \RawData:=buf, \ReadNoOfBytes:=4, \NoRecBytes:=count, \Time:=WAIT_MAX;
    IF count <> 4 RETURN;
    UnpackRawBytes buf, 1, size, \IntX:=DINT;
    IF size <> 20 RETURN;
    ClearRawBytes buf;
    SocketReceive client_socket, \RawData:=buf, \ReadNoOfBytes:=20, \NoRecBytes:=count, \Time:=5;
    IF count <> 20 RETURN;
    UnpackRawBytes buf, 1, msgType, \IntX:=DINT;
    UnpackRawBytes buf, 5, commType, \IntX:=DINT;
    UnpackRawBytes buf, 9, replyCode, \IntX:=DINT;
    UnpackRawBytes buf, 13, side, \IntX:=DINT;
    UnpackRawBytes buf, 17, effort, \IntX:=DINT;

    ! Legacy 8008 uses zero as padding. It must never release a gripper.
    IF msgType <> 8010 OR commType <> 1 OR replyCode <> 0 RETURN;
    IF Abs(effort) > 200 RETURN;
    IF side = 1 THEN
        DispatchOrder ygOrderL, effort;
    ELSEIF side = 2 THEN
        DispatchOrder ygOrderR, effort;
    ELSE
        RETURN;
    ENDIF
    valid := TRUE;
ERROR
    RAISE;
ENDPROC

PROC main()
    VAR bool valid;

    ROS_init_socket server_socket, server_port;
    WHILE TRUE DO
        ROS_wait_for_client server_socket, client_socket;
        valid := TRUE;
        WHILE valid DO
            ReadAction valid;
            IF NOT valid THEN
                ErrWrite \W, "Invalid gripper request", "Expected 8010, side 1/2, effort -200..200.";
            ENDIF
        ENDWHILE
        SocketClose client_socket;
    ENDWHILE
ERROR (ERR_SOCK_TIMEOUT, ERR_SOCK_CLOSED)
    IF (ERRNO=ERR_SOCK_TIMEOUT) OR (ERRNO=ERR_SOCK_CLOSED) THEN
        SkipWarn;
        ExitCycle;
    ELSE
        RAISE;
    ENDIF
UNDO
    IF (SocketGetStatus(client_socket) <> SOCKET_CLOSED) SocketClose client_socket;
    IF (SocketGetStatus(server_socket) <> SOCKET_CLOSED) SocketClose server_socket;
ENDPROC

ENDMODULE
