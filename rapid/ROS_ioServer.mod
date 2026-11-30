MODULE ROS_ioServer

! Software License Agreement (BSD License)
!
! Copyright (c) 2026, MIKADO project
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
!   Neither the name of the MIKADO project nor the names of its contributors
!       may be used to endorse or promote derived from this software without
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

! IO Server: implements the industrial_io_client simple_message IO interface
! (IO_INFO / IO_READ / IO_WRITE services) over TCP.
!
! Wire protocol (identical to the Fanuc KAREL implementation in
! industrial_io_client_fanuc/karel, verified against the C++ client in
! industrial_core/industrial_io_client):
!   - 4-byte length prefix (excludes itself) + 12-byte header + message data,
!     all 32-bit values little-endian (handled by ROS_socket.sys)
!   - IO_INFO  (65200): req [message_id]
!                       reply [message_id, ctrlr_feat_mask, num_items,
!                              (type, start, len, feat_mask)*]
!   - IO_READ  (65201): req [message_id, num_items, (type, index)*]
!                       reply [message_id, timestamp, num_items,
!                              (type, index, result, value)*]
!   - IO_WRITE (65202): req [message_id, num_items, (type, index, value)*]
!                       reply [message_id, timestamp, num_items,
!                              (type, index, result)*]
!   - per-item result: 1 = success, 2 = failure
!   - only digital input (io_din -> "di<n>") and digital output
!     (io_dout -> "do<n>") are supported; all other IO types report failure.
!
! Run this module in a separate (non-motion) task, same as ROS_stateServer.mod.

LOCAL CONST num server_port := 11003;

! number of digital signals advertised by the IO_INFO service
LOCAL CONST num num_di_signals := 16;
LOCAL CONST num num_do_signals := 16;

! RAPID rawbytes is limited; keep the number of items per request bounded
LOCAL CONST num max_io_items := 32;

LOCAL VAR socketdev server_socket;
LOCAL VAR socketdev client_socket;

! request buffers
LOCAL VAR num req_message_id;
LOCAL VAR num req_num_items;
LOCAL VAR num req_type{max_io_items};
LOCAL VAR num req_index{max_io_items};
LOCAL VAR num req_value{max_io_items};

! reply message
LOCAL VAR ROS_msg reply_msg;

! alias variables for dynamic (runtime-name) signal access via AliasIO
LOCAL VAR signaldi alias_di;
LOCAL VAR signaldo alias_do;

! clock for the reply timestamp (see io_timestamp)
LOCAL VAR clock io_clk;

! ROS_messages.sys (loaded in this task) references a MIKADO_connection_info
! variable in its trajectory routines, which the IO server never calls.
! That variable normally lives in ROS_stateServer.mod; declare it here too so
! the task check in this task can resolve the references. Must not be LOCAL,
! otherwise ROS_messages.sys cannot see it.
VAR MIKADO_connection_info connection_info;

PROC main()
    ! restart the reply-timestamp clock on every program cycle
    ClkReset io_clk;
    ClkStart io_clk;

    TPWrite "[IOServer] Waiting for connection.";
    ROS_init_socket server_socket, server_port;
    ROS_wait_for_client server_socket, client_socket, "IOServer";

    ! main loop -> receive IO requests and process them
    WHILE ( true ) DO
        io_server_receive client_socket;
    ENDWHILE

ERROR (ERR_SOCK_TIMEOUT, ERR_SOCK_CLOSED)
    IF (ERRNO=ERR_SOCK_TIMEOUT) OR (ERRNO=ERR_SOCK_CLOSED) THEN
        SkipWarn;
        ErrWrite \W, "[IOServer] ROS IOServer disconnect", "Connection lost.  Waiting for new connection.";
        ExitCycle;  ! restart program -> wait for new client
    ELSE
        ErrWrite \W, "[IOServer] ROS IOServer unhandled error", "Error code: " + ValToStr(ERRNO);
        TRYNEXT;
    ENDIF
UNDO
    IF (SocketGetStatus(client_socket) <> SOCKET_CLOSED) SocketClose client_socket;
    IF (SocketGetStatus(server_socket) <> SOCKET_CLOSED) SocketClose server_socket;
ENDPROC

!-------------------------------------------------------------------------------
! Receive one message (blocking, like the motion/state servers) and dispatch
! it. Comm errors propagate to main() for reconnect handling.
!-------------------------------------------------------------------------------
LOCAL PROC io_server_receive(VAR socketdev socket)
    VAR ROS_msg message;

    ROS_receive_msg socket, message;
    io_msg_callback message;

ERROR
    ! raise comm errors to calling code
    RAISE;
ENDPROC

!-------------------------------------------------------------------------------
! Dispatch message by type
!-------------------------------------------------------------------------------
LOCAL PROC io_msg_callback(VAR ROS_msg message)
    TEST message.header.msg_type
    CASE ROS_MSG_TYPE_IO_INFO:
        handle_io_info message;
    CASE ROS_MSG_TYPE_IO_READ:
        handle_io_read message;
    CASE ROS_MSG_TYPE_IO_WRITE:
        handle_io_write message;
    DEFAULT:
        ! unknown message type: reply FAILURE for service requests, else ignore
        IF (message.header.comm_type = ROS_COM_TYPE_SRV_REQ) THEN
            send_simple_reply message.header.msg_type, ROS_REPLY_TYPE_FAILURE;
            IF(isDebug) THEN
                TPWrite "[IOServer] Unknown msg type: " + ValToStr(message.header.msg_type);
            ENDIF
        ENDIF
    ENDTEST
ERROR
    ! raise errors to calling code
    RAISE;
ENDPROC

!-------------------------------------------------------------------------------
! IO_INFO: report supported IO types and ranges
!-------------------------------------------------------------------------------
LOCAL PROC handle_io_info(VAR ROS_msg message)
    ! request data: [message_id]
    IF (RawBytesLen(message.data) < 4) THEN
        send_simple_reply message.header.msg_type, ROS_REPLY_TYPE_FAILURE;
        RETURN;
    ENDIF

    UnpackRawBytes message.data, 1, req_message_id, \IntX:=DINT;

    IF (message.header.comm_type <> ROS_COM_TYPE_SRV_REQ) THEN
        RETURN;  ! only service requests are answered
    ENDIF

    ! reply data: [message_id, ctrlr_feat_mask, num_items,
    !              (type, start, len, feat_mask)*]
    ClearRawBytes reply_msg.data;
    PackRawBytes req_message_id,    reply_msg.data, 1,  \IntX:=DINT;
    PackRawBytes 0,                 reply_msg.data, 5,  \IntX:=DINT;  ! ctrlr_feat_mask
    PackRawBytes 2,                 reply_msg.data, 9,  \IntX:=DINT;  ! num_items
    PackRawBytes ROS_IO_TYPE_DIN,   reply_msg.data, 13, \IntX:=DINT;  ! item 0: type
    PackRawBytes 1,                 reply_msg.data, 17, \IntX:=DINT;  ! item 0: start (index 1..num)
    PackRawBytes num_di_signals,    reply_msg.data, 21, \IntX:=DINT;  ! item 0: len
    PackRawBytes 0,                 reply_msg.data, 25, \IntX:=DINT;  ! item 0: feat_mask
    PackRawBytes ROS_IO_TYPE_DOUT,  reply_msg.data, 29, \IntX:=DINT;  ! item 1: type
    PackRawBytes 1,                 reply_msg.data, 33, \IntX:=DINT;  ! item 1: start
    PackRawBytes num_do_signals,    reply_msg.data, 37, \IntX:=DINT;  ! item 1: len
    PackRawBytes 0,                 reply_msg.data, 41, \IntX:=DINT;  ! item 1: feat_mask

    reply_msg.header := [message.header.msg_type, ROS_COM_TYPE_SRV_REPLY, ROS_REPLY_TYPE_SUCCESS];
    ROS_send_msg client_socket, reply_msg;
ERROR
    RAISE;
ENDPROC

!-------------------------------------------------------------------------------
! IO_READ: read digital input / output values
!-------------------------------------------------------------------------------
LOCAL PROC handle_io_read(VAR ROS_msg message)
    VAR num i;
    VAR num result;
    VAR num value;
    VAR num curr_byte;
    VAR num reply_byte;

    IF (message.header.comm_type <> ROS_COM_TYPE_SRV_REQ) THEN
        RETURN;
    ENDIF

    ! decode request: [message_id, num_items, (type, index)*]
    IF (RawBytesLen(message.data) < 8) THEN
        send_simple_reply message.header.msg_type, ROS_REPLY_TYPE_FAILURE;
        RETURN;
    ENDIF
    UnpackRawBytes message.data, 1, req_message_id, \IntX:=DINT;
    UnpackRawBytes message.data, 5, req_num_items, \IntX:=DINT;
    IF (req_num_items < 1) OR (req_num_items > max_io_items) THEN
        send_simple_reply message.header.msg_type, ROS_REPLY_TYPE_FAILURE;
        RETURN;
    ENDIF
    IF (RawBytesLen(message.data) < 8 + req_num_items * 8) THEN
        send_simple_reply message.header.msg_type, ROS_REPLY_TYPE_FAILURE;
        RETURN;
    ENDIF

    curr_byte := 9;
    FOR i FROM 1 TO req_num_items DO
        UnpackRawBytes message.data, curr_byte, req_type{i}, \IntX:=DINT;
        curr_byte := curr_byte + 4;
        UnpackRawBytes message.data, curr_byte, req_index{i}, \IntX:=DINT;
        curr_byte := curr_byte + 4;
    ENDFOR

    ! build reply: [message_id, timestamp, num_items, (type, index, result, value)*]
    ClearRawBytes reply_msg.data;
    PackRawBytes req_message_id,   reply_msg.data, 1, \IntX:=DINT;
    PackRawBytes io_timestamp(),   reply_msg.data, 5, \IntX:=DINT;
    PackRawBytes req_num_items,    reply_msg.data, 9, \IntX:=DINT;

    reply_byte := 13;
    FOR i FROM 1 TO req_num_items DO
        result := ROS_REPLY_TYPE_FAILURE;
        value := 0;
        TEST req_type{i}
        CASE ROS_IO_TYPE_DIN:
            IF io_read_din(req_index{i}, value) THEN
                result := ROS_REPLY_TYPE_SUCCESS;
            ENDIF
        CASE ROS_IO_TYPE_DOUT:
            IF io_read_dout(req_index{i}, value) THEN
                result := ROS_REPLY_TYPE_SUCCESS;
            ENDIF
        DEFAULT:
            ! unsupported IO type
        ENDTEST

        PackRawBytes req_type{i},  reply_msg.data, reply_byte,      \IntX:=DINT;
        PackRawBytes req_index{i}, reply_msg.data, reply_byte + 4,  \IntX:=DINT;
        PackRawBytes result,       reply_msg.data, reply_byte + 8,  \IntX:=DINT;
        PackRawBytes value,        reply_msg.data, reply_byte + 12, \IntX:=DINT;
        reply_byte := reply_byte + 16;
    ENDFOR

    reply_msg.header := [message.header.msg_type, ROS_COM_TYPE_SRV_REPLY, ROS_REPLY_TYPE_SUCCESS];
    ROS_send_msg client_socket, reply_msg;
ERROR
    RAISE;
ENDPROC

!-------------------------------------------------------------------------------
! IO_WRITE: write digital output values (writes to inputs are rejected)
!-------------------------------------------------------------------------------
LOCAL PROC handle_io_write(VAR ROS_msg message)
    VAR num i;
    VAR num result;
    VAR num curr_byte;
    VAR num reply_byte;

    IF (message.header.comm_type <> ROS_COM_TYPE_SRV_REQ) THEN
        RETURN;
    ENDIF

    ! decode request: [message_id, num_items, (type, index, value)*]
    IF (RawBytesLen(message.data) < 8) THEN
        send_simple_reply message.header.msg_type, ROS_REPLY_TYPE_FAILURE;
        RETURN;
    ENDIF
    UnpackRawBytes message.data, 1, req_message_id, \IntX:=DINT;
    UnpackRawBytes message.data, 5, req_num_items, \IntX:=DINT;
    IF (req_num_items < 1) OR (req_num_items > max_io_items) THEN
        send_simple_reply message.header.msg_type, ROS_REPLY_TYPE_FAILURE;
        RETURN;
    ENDIF
    IF (RawBytesLen(message.data) < 8 + req_num_items * 12) THEN
        send_simple_reply message.header.msg_type, ROS_REPLY_TYPE_FAILURE;
        RETURN;
    ENDIF

    curr_byte := 9;
    FOR i FROM 1 TO req_num_items DO
        UnpackRawBytes message.data, curr_byte, req_type{i}, \IntX:=DINT;
        curr_byte := curr_byte + 4;
        UnpackRawBytes message.data, curr_byte, req_index{i}, \IntX:=DINT;
        curr_byte := curr_byte + 4;
        UnpackRawBytes message.data, curr_byte, req_value{i}, \IntX:=DINT;
        curr_byte := curr_byte + 4;
    ENDFOR

    ! build reply: [message_id, timestamp, num_items, (type, index, result)*]
    ClearRawBytes reply_msg.data;
    PackRawBytes req_message_id,   reply_msg.data, 1, \IntX:=DINT;
    PackRawBytes io_timestamp(),   reply_msg.data, 5, \IntX:=DINT;
    PackRawBytes req_num_items,    reply_msg.data, 9, \IntX:=DINT;

    reply_byte := 13;
    FOR i FROM 1 TO req_num_items DO
        result := ROS_REPLY_TYPE_FAILURE;
        TEST req_type{i}
        CASE ROS_IO_TYPE_DOUT:
            IF io_write_dout(req_index{i}, req_value{i}) THEN
                result := ROS_REPLY_TYPE_SUCCESS;
            ENDIF
        DEFAULT:
            ! unsupported IO type / not writable (e.g. inputs)
        ENDTEST

        PackRawBytes req_type{i},  reply_msg.data, reply_byte,      \IntX:=DINT;
        PackRawBytes req_index{i}, reply_msg.data, reply_byte + 4,  \IntX:=DINT;
        PackRawBytes result,       reply_msg.data, reply_byte + 8,  \IntX:=DINT;
        reply_byte := reply_byte + 12;
    ENDFOR

    reply_msg.header := [message.header.msg_type, ROS_COM_TYPE_SRV_REPLY, ROS_REPLY_TYPE_SUCCESS];
    ROS_send_msg client_socket, reply_msg;
ERROR
    RAISE;
ENDPROC

!-------------------------------------------------------------------------------
! Reply with header only (no data payload) - used for failure replies
!-------------------------------------------------------------------------------
LOCAL PROC send_simple_reply(num msg_type, num reply_code)
    reply_msg.header := [msg_type, ROS_COM_TYPE_SRV_REPLY, reply_code];
    ClearRawBytes reply_msg.data;
    ROS_send_msg client_socket, reply_msg;
ERROR
    RAISE;
ENDPROC

!-------------------------------------------------------------------------------
! Signal name from IO type + index: "di<n>" / "do<n>"
!-------------------------------------------------------------------------------
LOCAL FUNC string io_signal_name(num io_type, num index)
    TEST io_type
    CASE ROS_IO_TYPE_DIN:
        RETURN "di" + NumToStr(index, 0);
    CASE ROS_IO_TYPE_DOUT:
        RETURN "do" + NumToStr(index, 0);
    DEFAULT:
        RETURN "";
    ENDTEST
ENDFUNC

!-------------------------------------------------------------------------------
! Read a digital input signal. Returns TRUE on success.
! Signal access is isolated in its own routine so that an invalid signal
! name raises an error here (caught locally) instead of aborting the whole
! request.
!-------------------------------------------------------------------------------
LOCAL FUNC bool io_read_din(num index, VAR num value)
    VAR string signal_name;
    VAR num dvalue;

    signal_name := io_signal_name(ROS_IO_TYPE_DIN, index);
    IF (signal_name = "") OR (index < 1) THEN
        RETURN FALSE;
    ENDIF
    ! DInput() expects signaldi, not string: bind the name to an alias first.
    ! AliasIO raises ERR_NAME_INVALID for a nonexistent signal (caught below).
    AliasIO signal_name, alias_di;
    dvalue := DInput(alias_di);
    value := dvalue;
    RETURN TRUE;
ERROR
    IF (ERRNO = ERR_NAME_INVALID) OR (ERRNO = ERR_ARGVALERR) THEN
        ! signal does not exist
        SkipWarn;
        RETURN FALSE;
    ELSE
        RAISE;
    ENDIF
ENDFUNC

!-------------------------------------------------------------------------------
! Read a digital output signal. Returns TRUE on success.
!-------------------------------------------------------------------------------
LOCAL FUNC bool io_read_dout(num index, VAR num value)
    VAR string signal_name;
    VAR num dvalue;

    signal_name := io_signal_name(ROS_IO_TYPE_DOUT, index);
    IF (signal_name = "") OR (index < 1) THEN
        RETURN FALSE;
    ENDIF
    ! DOutput() expects signaldo, not string: bind the name to an alias first.
    AliasIO signal_name, alias_do;
    dvalue := DOutput(alias_do);
    value := dvalue;
    RETURN TRUE;
ERROR
    IF (ERRNO = ERR_NAME_INVALID) OR (ERRNO = ERR_ARGVALERR) THEN
        ! signal does not exist
        SkipWarn;
        RETURN FALSE;
    ELSE
        RAISE;
    ENDIF
ENDFUNC

!-------------------------------------------------------------------------------
! Write a digital output signal. Returns TRUE on success.
!-------------------------------------------------------------------------------
LOCAL FUNC bool io_write_dout(num index, num value)
    VAR string signal_name;

    signal_name := io_signal_name(ROS_IO_TYPE_DOUT, index);
    IF (signal_name = "") OR (index < 1) THEN
        RETURN FALSE;
    ENDIF
    IF (value <> 0) AND (value <> 1) THEN
        RETURN FALSE;
    ENDIF
    ! SetDO expects signaldo, not string: bind the name to an alias first.
    AliasIO signal_name, alias_do;
    SetDO alias_do, value;

    RETURN TRUE;
ERROR
    IF (ERRNO = ERR_NAME_INVALID) OR (ERRNO = ERR_ARGVALERR) THEN
        ! signal does not exist
        SkipWarn;
        RETURN FALSE;
    ELSE
        RAISE;
    ENDIF
ENDFUNC

!-------------------------------------------------------------------------------
! Timestamp: elapsed seconds since server start, used as reply timestamp.
! (ClkRead is used instead of GetTime, which is not available on older
! RobotWare versions. The C++ client only forwards the timestamp without
! interpreting it.)
!-------------------------------------------------------------------------------
LOCAL FUNC num io_timestamp()
    RETURN Round(ClkRead(io_clk));
ENDFUNC

ENDMODULE
