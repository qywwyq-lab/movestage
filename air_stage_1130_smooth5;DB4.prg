#/ Controller version = 4.00
#/ Date = 11/30/2026 10:41 PM
#/ User remarks = 
#0
!PNAME=homing
! Homing method 17:
!   - Move in the negative direction.
!   - Stop when the negative/left hardware limit is touched.
!   - Set the current feedback position to HOME_OFFSET, default 0.
!
! Load this program into buffer 6, then run it from the terminal with:
! #6X
!
! IMPORTANT:
!   HOME_VEL_MM_S is clamped to MAX_HOME_VEL_MM_S = 1 mm/s.
!   If your controller user unit is not mm, set UNITS_PER_MM correctly.

GLOBAL INT AXIS
GLOBAL INT TIMEOUT_MS
GLOBAL INT SETTLE_MS

GLOBAL REAL UNITS_PER_MM
GLOBAL REAL MAX_HOME_VEL_MM_S
GLOBAL REAL HOME_VEL_MM_S
GLOBAL REAL HOME_VEL
GLOBAL REAL HOME_ACC_MM_S2
GLOBAL REAL HOME_DEC_MM_S2
GLOBAL REAL HOME_JERK_MM_S3
GLOBAL REAL HOME_KDEC_MM_S2
GLOBAL REAL HOME_ACC
GLOBAL REAL HOME_DEC
GLOBAL REAL HOME_JERK
GLOBAL REAL HOME_KDEC
GLOBAL REAL HOME_OFFSET
GLOBAL REAL OLD_VEL
GLOBAL REAL OLD_ACC
GLOBAL REAL OLD_DEC
GLOBAL REAL OLD_JERK
GLOBAL REAL OLD_KDEC

AXIS = 0

! Set this to your scale. If ACS user units are mm, leave it as 1.
UNITS_PER_MM = 1
! change both V
MAX_HOME_VEL_MM_S = 5
HOME_VEL_MM_S = 5

HOME_ACC_MM_S2 = 5
HOME_DEC_MM_S2 = 5
HOME_JERK_MM_S3 = 100
HOME_KDEC_MM_S2 = 10

HOME_OFFSET = 0
TIMEOUT_MS = 120000
SETTLE_MS = 100

IF (ABS(HOME_VEL_MM_S) > MAX_HOME_VEL_MM_S)
    DISP "WARNING: requested homing speed %f mm/s exceeds 1 mm/s. Clamping to 1 mm/s.", HOME_VEL_MM_S
    HOME_VEL_MM_S = MAX_HOME_VEL_MM_S
END

HOME_VEL = HOME_VEL_MM_S * UNITS_PER_MM
HOME_ACC = HOME_ACC_MM_S2 * UNITS_PER_MM
HOME_DEC = HOME_DEC_MM_S2 * UNITS_PER_MM
HOME_JERK = HOME_JERK_MM_S3 * UNITS_PER_MM
HOME_KDEC = HOME_KDEC_MM_S2 * UNITS_PER_MM

OLD_VEL = VEL(AXIS)
OLD_ACC = ACC(AXIS)
OLD_DEC = DEC(AXIS)
OLD_JERK = JERK(AXIS)
OLD_KDEC = KDEC(AXIS)

DISP "Starting homing method 17 on axis %i.", AXIS
DISP "Homing speed = %f mm/s (%f user_units/s).", HOME_VEL_MM_S, HOME_VEL

! Keep hardware limit fault detection enabled, but disable default response
! during homing so the program can stop the axis and set home position.
FMASK(AXIS).#LL = 1
FDEF(AXIS).#LL = 0
FDEF(AXIS).#RL = 0

! Ignore software travel limits while searching for the hardware limit.
FMASK(AXIS).#SLL = 0
FMASK(AXIS).#SRL = 0

VEL(AXIS) = HOME_VEL
ACC(AXIS) = HOME_ACC
DEC(AXIS) = HOME_DEC
JERK(AXIS) = HOME_JERK
KDEC(AXIS) = HOME_KDEC

MFLAGS(AXIS).#HOME = 0

ENABLE (AXIS)
TILL MST(AXIS).#ENABLED, TIMEOUT_MS
IF (^MST(AXIS).#ENABLED)
    DISP "ERROR: axis %i did not enable before timeout.", AXIS
    GOTO HOME_FAILED
END

IF (FAULT(AXIS).#LL)
    DISP "Axis %i is already on negative limit. Setting current position to home.", AXIS
    GOTO SET_HOME_POSITION
END

DISP "Jogging axis %i toward negative limit.", AXIS
JOG/v (AXIS), -HOME_VEL
WAIT 50

TILL FAULT(AXIS).#LL, TIMEOUT_MS
IF (^FAULT(AXIS).#LL)
    DISP "ERROR: negative limit was not reached before timeout."
    HALT (AXIS)
    GOTO HOME_FAILED
END

DISP "Negative limit touched. Stopping axis."
HALT (AXIS)
WAIT 50

TILL MST(AXIS).#INPOS, TIMEOUT_MS
IF (^MST(AXIS).#INPOS)
    DISP "ERROR: axis %i did not settle after touching negative limit.", AXIS
    GOTO HOME_FAILED
END

SET_HOME_POSITION:
WAIT SETTLE_MS
SET FPOS(AXIS) = HOME_OFFSET
SET RPOS(AXIS) = HOME_OFFSET
MFLAGS(AXIS).#HOME = 1

DISP "Homing method 17 complete. Axis %i FPOS set to %f.", AXIS, HOME_OFFSET
GOTO HOME_END

HOME_FAILED:
MFLAGS(AXIS).#HOME = 0
DISP "Homing method 17 failed on axis %i.", AXIS

HOME_END:
VEL(AXIS) = OLD_VEL
ACC(AXIS) = OLD_ACC
DEC(AXIS) = OLD_DEC
JERK(AXIS) = OLD_JERK
KDEC(AXIS) = OLD_KDEC

FMASK(AXIS).#SLL = 1
FMASK(AXIS).#SRL = 1
FDEF(AXIS).#LL = 1
FDEF(AXIS).#RL = 1

STOP

! Optional abort input: IN0.1 kills the axis while this program is active.
ON IN0.1
    KILL (AXIS)
    MFLAGS(AXIS).#HOME = 0
    STOP
RET
#1
!PNAME=old trmove
REAL S_START,S_END,S_GO_MS,S_WAIT_MS,S_BACK_V
REAL S_ACC,S_DEC,S_JERK,S_PI,S_T,S_DT,S_DX,S_U,S_A,S_J
REAL S_PV(2)(1000)
INT S_I
S_START=250
S_END=230
S_GO_MS=300
S_WAIT_MS=1000
S_BACK_V=100
S_ACC=10000
S_DEC=10000
S_JERK=100000
IF (S_GO_MS<=0) | (S_WAIT_MS<0) | (S_BACK_V<=0) | (S_ACC<=0) | (S_DEC<=0) | (S_JERK<=0)
    STOP
END
S_PI=ACOS(-1)
S_T=S_GO_MS*0.001
S_DT=S_GO_MS/1000
S_DX=S_END-S_START
S_A=4*S_PI*S_PI*ABS(S_DX)/(S_T*S_T)
S_J=(1+2*S_PI)*ABS(S_DX)/(S_T)
DISP S_A
DISP S_J
IF (S_A>S_ACC) | (S_A>S_DEC) | (S_J>S_JERK)
    DISP "Increase S_GO_MS"
    STOP
END
S_I=0
WHILE (S_I<1000)
    S_U=(S_I+1)*0.001
    S_PV(0)(S_I)=S_START+S_DX*(S_U-SIN(2*S_PI*S_U)/(2*S_PI))
    S_PV(1)(S_I)=S_DX/S_T*(1-COS(2*S_PI*S_U))
    S_I=S_I+1
END
S_PV(0)(999)=S_END
S_PV(1)(999)=0
WHILE (1)
    ! IF (^MST(0).#ENABLED) | AST(0).#MOVE | (^MST(0).#INPOS) | (ABS(FPOS(0)-S_START)>0.1) | (ABS(RPOS(0)-S_START)>0.1) | (S_DEC>KDEC(0))
	IF (^MST(0).#ENABLED) | AST(0).#MOVE | (^MST(0).#INPOS)  | (S_DEC>KDEC(0))
	    
        STOP
    END
    TILL (IN(0).(22)=0)
    DISP "ARMED"
    TILL (IN(0).(22)=1)
    IF (^MST(0).#ENABLED) | AST(0).#MOVE | (^MST(0).#INPOS)
        STOP
    END
    PVSPLINE (0),S_DT
    MPOINT (0),S_PV,1000
    ENDS (0)
    WAIT 10
    TILL ^AST(0).#MOVE
    TILL MST(0).#INPOS
    IF (^MST(0).#ENABLED)
        STOP
    END
    WAIT S_WAIT_MS
    IF (^MST(0).#ENABLED) | AST(0).#MOVE | (^MST(0).#INPOS) | (S_DEC>KDEC(0))
	    DISP "123"
        STOP
    END
    ACC(0)=S_ACC
    DEC(0)=S_DEC
    ! JERK(0)=S_JERK
	VEL(0)=S_BACK_V
    PTP(0),S_START
    TILL MST(0).#INPOS
END
STOP
#2
!PNAME=trigger

INT i
REAL t
WHILE (1)
	TILL (IN(0).(22)=1)
	DISP "TRIGGERED"
	
	i=i+1
	t=TIME
	DISP t
	WAIT 500
	TILL (IN(0).(22)=0)
	
END
STOP
#3
!PNAME=move

GLOBAL REAL total_time,wait_time
GLOBAL REAL start_point
GLOBAL REAL end_point
GLOBAL INT points
GLOBAL REAL delta_t,t_from_start
GLOBAL REAL PVlist(2)(1000)
GLOBAL REAL V_0
GLOBAL INT i
GLOBAL REAL pi
pi=3.14159265

start_point=400 ! start position in mm
end_point=100 ! end position in mm
total_time=5000 ! total time in ms
wait_time=1000

points=1000
delta_t=total_time/points
i=0
V_0=(end_point-start_point)/total_time*1000
WHILE (i<points)
	t_from_start=i*delta_t
	
	PVlist(0)(i)=V_0*t_from_start/1000-V_0*total_time/1000/2/pi*sin(t_from_start/total_time*2*pi)+start_point
	PVlist(1)(i)=(1-cos(t_from_start/total_time*2*pi))*V_0
	i=i+1
end

ENABLE (0)

VEL(0)=1000
ACC(0)=5000
DEC(0)=5000

SRLIMIT(0) = 2000
SLLIMIT(0) = -2000
FCLEAR(0)

PTP(0),start_point
WAIT 3000
PVSPLINE(0),delta_t
MPOINT(0),PVlist,points
ENDS(0)

WAIT wait_time
PTP(0),start_point

STOP
#4
!PNAME=new trome DB
REAL S_START,S_END,S_GO_MS,S_WAIT_MS,S_BACK_V,S_VL,S_AL,S_JL
REAL S_PI,S_T,S_DX,S_U,S_TARGET,S_MIN_MS(3),S_PV(2)(10000)
INT S_I,S_NPTS
S_NPTS=1000                ! Integer point count: 1..10000; use enough points.
S_START=250                ! Initial positioning and return destination, mm.
S_END=200                  ! Outbound destination, mm.
S_GO_MS=500                ! Outbound time, ms; must be positive.
S_WAIT_MS=1000             ! Dwell after arrival, ms; must be nonnegative.
S_BACK_V=100               ! Initial positioning and return speed, mm/s.
S_VL=XVEL(0)               ! Configured velocity threshold, mm/s.
S_AL=XACC(0)               ! Configured acceleration threshold, mm/s^2.
S_JL=100000                ! User-selected jerk limit, mm/s^3.
S_PI=ACOS(-1); S_T=S_GO_MS*0.001; S_DX=S_END-S_START
DISP "XVEL=",XVEL(0)
DISP "XACC=",XACC(0)
DISP "GO peaks V/A/J: %f / %f / %f",2*ABS(S_DX)/S_T,2*S_PI*ABS(S_DX)/(S_T*S_T),4*S_PI*S_PI*ABS(S_DX)/(S_T*S_T*S_T)
! Analytic peaks of the requested curve; all limits must be positive.
S_MIN_MS(0)=2000*ABS(S_DX)/S_VL
S_MIN_MS(1)=1000*SQRT(2*S_PI*ABS(S_DX)/S_AL)
S_MIN_MS(2)=1000*POW(4*S_PI*S_PI*ABS(S_DX)/S_JL,1.0/3.0)
! Report an infeasible requested time; do not change user parameters.
IF S_GO_MS<MAX(S_MIN_MS)
    DISP "GO_MS=%f too short; minimum by V/A/J: %f / %f / %f ms.",S_GO_MS,S_MIN_MS(0),S_MIN_MS(1),S_MIN_MS(2)
    DISP "Set GO_MS >= %f (margin included), or reduce distance.",CEIL(1.05*MAX(S_MIN_MS))
    STOP
END
! Future position/velocity samples; initial point is supplied by the axis.
S_I=0
WHILE S_I<S_NPTS
    S_U=(S_I+1)*1.0/S_NPTS
    S_PV(0)(S_I)=S_START+S_DX*(S_U-SIN(2*S_PI*S_U)/(2*S_PI))
    S_PV(1)(S_I)=S_DX/S_T*(1-COS(2*S_PI*S_U))
    S_I=S_I+1
END
S_PV(0)(S_NPTS-1)=S_END; S_PV(1)(S_NPTS-1)=0

ENABLE (0)
TILL MST(0).#ENABLED,5000
WHILE 1                    ! First positioning, then return on each cycle.
    IF (^MST(0).#ENABLED) | (MERR(0)<>0) | AST(0).#MOVE
        GOTO S_FAILED
    END
    S_TARGET=S_START
    PTP/v (0),S_START,S_BACK_V
    CALL S_WAIT_TARGET
    TILL (IN(0).(22)=0) | (^MST(0).#ENABLED) | (MERR(0)<>0)
    CALL S_WAIT_TARGET
    DISP "ARMED: send IN0.22 low-to-high trigger."
    TILL (IN(0).(22)=1) | (^MST(0).#ENABLED) | (MERR(0)<>0)
    CALL S_WAIT_TARGET      ! Wait for settled state before outbound motion.
    S_TARGET=S_END
    PVSPLINE (0),S_GO_MS/S_NPTS
    MPOINT (0),S_PV,S_NPTS
    ENDS (0)
    CALL S_WAIT_TARGET
    IF S_WAIT_MS>0
        TILL (^MST(0).#ENABLED) | (MERR(0)<>0),S_WAIT_MS
    END                    ! Triggers during motion/dwell are not queued.
END
STOP
S_WAIT_TARGET:             ! No arrival timeout; exit on disable/error.
TILL ((^AST(0).#MOVE) & MST(0).#INPOS & (ABS(RPOS(0)-S_TARGET)<=0.000001)) | (^MST(0).#ENABLED) | (MERR(0)<>0)
IF (^MST(0).#ENABLED) | (MERR(0)<>0)
    GOTO S_FAILED
END
RET
S_FAILED:
DISP "MERR=",MERR(0)," MST=",MST(0)," AST=",AST(0)
DISP "FAULT=",FAULT(0)," FPOS=",FPOS(0)," RPOS=",RPOS(0)
IF MST(0).#ENABLED
    HALT (0)               ! Assumes exclusive control of axis 0.
END
STOP

#5
!PNAME=sin trmoveback 
REAL S_START,S_END,S_GO_MS,S_WAIT_MS,S_BACK_V,S_VL,S_AL,S_JL
REAL S_PI,S_T,S_DX,S_U,S_TARGET,S_MIN_MS(3),S_PV(2)(10000),S_RPV(2)(10000)
INT S_I,S_NPTS
S_NPTS=1000                ! Integer point count: 1..10000; use enough points.
S_START=250                ! Initial positioning and return destination, mm.
S_END=200                  ! Outbound destination, mm.
S_GO_MS=500                ! Duration of EACH direction, ms; must be positive.
S_WAIT_MS=1000             ! Dwell at S_END after arrival, ms; nonnegative.
S_BACK_V=100               ! PTP speed for INITIAL positioning ONLY, mm/s.
S_VL=XVEL(0)               ! Configured velocity threshold, mm/s.
S_AL=XACC(0)               ! Configured acceleration threshold, mm/s^2.
S_JL=100000                ! User-selected jerk limit, mm/s^3.
S_PI=ACOS(-1); S_T=S_GO_MS*0.001; S_DX=S_END-S_START
DISP "GO peaks V/A/J: %f / %f / %f",2*ABS(S_DX)/S_T,2*S_PI*ABS(S_DX)/(S_T*S_T),4*S_PI*S_PI*ABS(S_DX)/(S_T*S_T*S_T)
! Equal distance and time give equal peak magnitudes in both directions.
S_MIN_MS(0)=2000*ABS(S_DX)/S_VL
S_MIN_MS(1)=1000*SQRT(2*S_PI*ABS(S_DX)/S_AL)
S_MIN_MS(2)=1000*POW(4*S_PI*S_PI*ABS(S_DX)/S_JL,1.0/3.0)
! Report an infeasible requested time; do not change user parameters.
IF S_GO_MS<MAX(S_MIN_MS)
    DISP "GO_MS=%f too short; minimum by V/A/J: %f / %f / %f ms.",S_GO_MS,S_MIN_MS(0),S_MIN_MS(1),S_MIN_MS(2)
    DISP "Set GO_MS >= %f (margin included), or reduce distance.",CEIL(1.05*MAX(S_MIN_MS))
    STOP
END
! Build both tables once; return positions are mirrored, velocities reversed.
S_I=0
WHILE S_I<S_NPTS
    S_U=(S_I+1)*1.0/S_NPTS
    S_PV(0)(S_I)=S_START+S_DX*(S_U-SIN(2*S_PI*S_U)/(2*S_PI))
    S_PV(1)(S_I)=S_DX/S_T*(1-COS(2*S_PI*S_U))
    S_RPV(0)(S_I)=S_START+S_END-S_PV(0)(S_I)
    S_RPV(1)(S_I)=-S_PV(1)(S_I)
    S_I=S_I+1
END
S_PV(0)(S_NPTS-1)=S_END; S_PV(1)(S_NPTS-1)=0
S_RPV(0)(S_NPTS-1)=S_START; S_RPV(1)(S_NPTS-1)=0
ENABLE (0)
TILL MST(0).#ENABLED,5000
IF (^MST(0).#ENABLED) | (MERR(0)<>0) | AST(0).#MOVE
    GOTO S_FAILED
END
S_TARGET=S_START
PTP/v (0),S_START,S_BACK_V
CALL S_WAIT_TARGET
WHILE 1                    ! Trigger, outbound spline, dwell, return spline.
    TILL (IN(0).(22)=0) | (^MST(0).#ENABLED) | (MERR(0)<>0)
    CALL S_WAIT_TARGET
    DISP "ARMED: send IN0.22 low-to-high trigger."
    TILL (IN(0).(22)=1) | (^MST(0).#ENABLED) | (MERR(0)<>0)
    CALL S_WAIT_TARGET      ! Wait for settled state before outbound motion.
    S_TARGET=S_END
    PVSPLINE (0),S_GO_MS/S_NPTS
    MPOINT (0),S_PV,S_NPTS
    ENDS (0)
    CALL S_WAIT_TARGET
    IF S_WAIT_MS>0
        TILL (^MST(0).#ENABLED) | (MERR(0)<>0),S_WAIT_MS
    END                    ! Triggers during motion/dwell are not queued.
    CALL S_WAIT_TARGET      ! Still check S_END before commanding the return.
    S_TARGET=S_START
    PVSPLINE (0),S_GO_MS/S_NPTS
    MPOINT (0),S_RPV,S_NPTS
    ENDS (0)
    CALL S_WAIT_TARGET
END
STOP
S_WAIT_TARGET:             ! No arrival timeout; exit on disable/error.
TILL ((^AST(0).#MOVE) & MST(0).#INPOS & (ABS(RPOS(0)-S_TARGET)<=0.000001)) | (^MST(0).#ENABLED) | (MERR(0)<>0)
IF (^MST(0).#ENABLED) | (MERR(0)<>0)
    GOTO S_FAILED
END
RET
S_FAILED:
DISP "MERR=",MERR(0)," MST=",MST(0)," AST=",AST(0)
DISP "FAULT=",FAULT(0)," FPOS=",FPOS(0)," RPOS=",RPOS(0)
IF MST(0).#ENABLED
    HALT (0)               ! Assumes exclusive control of axis 0.
END
STOP

