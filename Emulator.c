//=============================================================================
//
//								SCAS
//
//=============================================================================

#include <stdio.h>
#include <signal.h>
#include <sched.h>
#include <netinet/in.h>
#include <unistd.h>
#include <sys/time.h>
#include <semaphore.h>
#include <errno.h>
#include <time.h>
#include <pthread.h>
#include "time.h"

#include "PDNA.h"
#include "DataConversion.h"
#include "ClosedLoopData.h"


#define TIMEOUT_DELAY   2000    // milliseconds

#define THREAD_1_PERIOD	1  		// 1st thread period in ms (millisecond)
#define THREAD_2_PERIOD	100  	// 2nd thread period in ms (millisecond)
#define CYCLE_RATE		(1000/THREAD_1_PERIOD) // program cycle rate in 1 second (... Hz)
#define ARRAYSIZE(x)  (sizeof(x)/sizeof(*(x)))

#define UDP_SENT_LEN	84
#define UDP_SENDPORT	27002
#define UDP_RECVPORT	27001
#define UDP_RECV_LEN	(12*4)

//debugger_4, dts_pc, debugger_2, sdya_plant
const char* ip_addr[] = { "192.168.1.185",  "192.168.1.194", "192.168.1.180", "192.168.1.195" };

struct timespec starttime;
struct timespec endtime;

// Model Variables

float input[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		// model input
unsigned int engaged[8] = {0,0,0,0,0,0,0,0};			// SCAS engage flag
unsigned int stuck[8] = {0,0,0,0,0,0,0,0};				// SCAS stack flag
unsigned int hardover_jam[8] = {0};


float x1k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//
float x2k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//
float x3k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//
float x4k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//
float x5k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//
float x6k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//
float x7k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//
float x8k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//

float yk[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		// model output
float inj[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//injected values

// Model Constants
float pi = 3.1415926536;		// pi

//float Lmax = 1.5;				// actuator half stroke [Vrms]
//float Lmin = 0.5;				// actuator half stroke [Vrms]
float La = 0.5;				// actuator half stroke [Vrms]
//float La = 0.6796;				// actuator half stroke [V/V]
float Iv = 0.008;				// EHSV rated current [A]

unsigned int iter = 1;
unsigned int act_num = 8;

// Fcc Open Parameters
unsigned int isFCC1Open[DQ_AI254_CHAN];
unsigned int isFCC2Open[DQ_AI254_CHAN];
unsigned int Fcc1OpenLVDTChannelsNumber = 0;
unsigned int Fcc2OpenLVDTChannelsNumber = 0;

// dt=0.0001
float A11 = 1.7553;
float A12 = -0.8968;
float A13 = 0.2819;
float A21 = 1.0000;
float A22 = 0.0000;
float A23 = 0.0000;
float A31 = 0.0000;
float A32 = 0.5000;
float A33 = 0.0000;
float B11 = 0.2500;
float B21 = 0.0000;
float B31 = 0.0000;
float C11 = 0.1639;
float C12 = 0.0725;
float C13 = 0.0786;
float D11 = 0.0086;

//***************** scheduler ****************
sem_t* pSem;

void timer_handler(int signum)
{
	//static int count = 0;
	sem_post(pSem);
	//printf("timer expired %d times\n", ++count);
}

int timer_create_Sem(int interval_usec)
{
	struct sigaction sa;
	struct itimerval timer;

	/* semaphore create */
	pSem = (sem_t*)malloc(sizeof(sem_t));
	if (sem_init(pSem, 0, 0) == -1 )
	{
		printf("sem_init failed, exit\n");
		return -1;
	}

	/* install timer handler as SIGALRM */
	memset(&sa, 0, sizeof(sa));
	sa.sa_handler = &timer_handler;
	sigaction(SIGALRM, &sa, NULL);

	/* timer to expire after ... msec and ... sec */
	timer.it_value.tv_sec = 0;
	timer.it_value.tv_usec = interval_usec;
	/*... and every ... msec and ... sec */
	timer.it_interval.tv_sec = 0;
	timer.it_interval.tv_usec = interval_usec;
	/* start real timer */
	setitimer(ITIMER_REAL, &timer, NULL);

	return 1;
}

// ************UDP part************

#include "math.h"
#define BROADCAST "255.255.255.255"
uint32 UDP_MessageCounter;
int UDP_OpenPort_Broadcast(int *fd, struct sockaddr_in *addr, int port)
{
    int ret;
    int bcastenable = 1;

    if ((*fd = socket(AF_INET, SOCK_DGRAM, PF_PACKET)) < 0)
    {
        perror("socket");
        exit(1);
    }

    if ((ret = setsockopt(*fd, SOL_SOCKET, SO_BROADCAST, &bcastenable, sizeof(bcastenable))) < 0)
    {
        perror("socket");
        exit(1);
    }

    /* set up destination address */
    addr->sin_family = AF_INET;
    addr->sin_addr.s_addr = inet_addr(BROADCAST);
    addr->sin_port=htons(port);

    return ret;

}

int UDP_OpenPort(int *fd)
{
    int ret;
    int opt = 1;

    if ((*fd = socket(AF_INET, SOCK_DGRAM, PF_PACKET)) < 0)
    {
        perror("socket");
        exit(1);
    }

    if ((ret = setsockopt(*fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt))) < 0)
    {
        perror("socket");
        exit(1);
    }

    return ret;

}

void UDP_Send(int fd, struct sockaddr_in addr, Byte *buffer, int length)
{
	if (sendto(fd, buffer, length, 0,(struct sockaddr *) &addr, sizeof(addr)) < 0)
    {
        perror("Error occurred in UDP sender ! Stop !");
        exit(1);
    }
}

void SetFloatInByteArray(Byte *byteArray, int byteArraySize, int *byteOffset, float value)
{
    int floatSize = 4;
    if (( *byteOffset + floatSize ) > byteArraySize)
    {
        printf("Does not fit into model output: %d, %g\n", *byteOffset, value);
        getchar(); exit(1);
    }

	// Convert little endian (windows byte order) to big endian (network byte order)
    Byte * pByte = (Byte *)(&value);
	byteArray[*byteOffset+0] = *(pByte+0);
	byteArray[*byteOffset+1] = *(pByte+1);
	byteArray[*byteOffset+2] = *(pByte+2);
	byteArray[*byteOffset+3] = *(pByte+3);

	*byteOffset += floatSize; // prepare for the next one.
}

void SetInt32InByteArray(char * byteArray, int byteArraySize, int *byteOffset, int32 value)
{
    int Int32Size = 4;
    if (( *byteOffset + Int32Size ) > byteArraySize)
    {
        printf("Does not fit into model output: %d, %d\n", *byteOffset, value);
        getchar(); exit(1);
    }

	// Convert little endian (windows byte order) to big endian (network byte order)
	char * pByte = (char *)(&value);
	byteArray[*byteOffset+0] = *(pByte+0);
	byteArray[*byteOffset+1] = *(pByte+1);
	byteArray[*byteOffset+2] = *(pByte+2);
	byteArray[*byteOffset+3] = *(pByte+3);

	*byteOffset += Int32Size; // prepare for the next one.
}

//***************************************************

// --
// Handler for SIGINT
//
int stop = FALSE;

void handler(int sig)
{
    stop = TRUE;
}

typedef struct
{
	bool	inj		;
	float	value	;
} InjValue;
typedef struct
{
	InjValue left_MraScas_1	;
	InjValue left_MraScas_2	;
	InjValue rightMraScas_1	;
	InjValue rightMraScas_2	;
	InjValue fwd__MraScas_1	;
	InjValue fwd__MraScas_2	;
	InjValue yaw__MraScas_1	;
	InjValue yaw__MraScas_2	;
} ScasAct;
ScasAct mySCAS;

// ----------------- model computation ------------------------
//
void Compute(void) {
	int i;
	float x1k_curr, x2k_curr, x3k_curr;
	for (i = 0; i < act_num; i++) {
		if(stuck[i] == 0 && engaged[i] == 0)
		{
				x1k[i] = 0.0;
				x2k[i] = 0.0;
				x3k[i] = 0.0;
				yk[i] = 0.0;
		}
		else if(stuck[i] == 0 && engaged[i] != 0)
		{
			// yk limitation
			if(yk[i] > La) {
				yk[i] = La;
			}
			else if (yk[i] < -La) {
				yk[i] = -La;
			}
			else {
				// model computation
				yk[i] = C11*x1k[i] + C12*x2k[i] + C13*x3k[i] + D11*(input[i]/2.0 - 0.0005);

				//ASsign current states
				x1k_curr = x1k[i] ;
				x2k_curr = x2k[i] ;
				x3k_curr = x3k[i] ;


				// next step values
				x1k[i] = A11*x1k_curr + A12*x2k_curr + A13*x3k_curr + B11*(input[i]/2.0 - 0.0005);
				x2k[i] = A21*x1k_curr + A22*x2k_curr + A23*x3k_curr + B21*(input[i]/2.0 - 0.0005);
				x3k[i] = A31*x1k_curr + A32*x2k_curr + A33*x3k_curr + B31*(input[i]/2.0 - 0.0005);
			}
		}
		else if(stuck[i] != 0 && (hardover_jam[i] != 0 || (hardover_jam[i] == 0 && engaged[i] != 0)))
		{
			 ClosedLoopCompute(x1k, x2k, x3k, x4k, x5k, x6k, x7k, x8k, yk, inj, i);
		}
		else
		{
			x1k[i] = 0.0;
			x2k[i] = 0.0;
			x3k[i] = 0.0;
			yk[i] = 0.0;
		}
	}
}


void UDP_HandleRcvdPacket(Byte *_payload, int startIndex)
{
	int index = startIndex;
	uint32 header, terminator, rxMsgCounter, injectionWord;
	GetUInt32(_payload,index,&index,&header  						); //00
	GetUInt32(_payload,index,&index,&rxMsgCounter					); //01
	GetUInt32(_payload,index,&index,&injectionWord					);
	Get_Float(_payload,index,&index,&mySCAS.left_MraScas_1.value 	);
	Get_Float(_payload,index,&index,&mySCAS.left_MraScas_2.value 	);
	Get_Float(_payload,index,&index,&mySCAS.rightMraScas_1.value 	); //05
	Get_Float(_payload,index,&index,&mySCAS.rightMraScas_2.value 	);
	Get_Float(_payload,index,&index,&mySCAS.fwd__MraScas_1.value 	);
	Get_Float(_payload,index,&index,&mySCAS.fwd__MraScas_2.value 	);
	Get_Float(_payload,index,&index,&mySCAS.yaw__MraScas_1.value 	);
	Get_Float(_payload,index,&index,&mySCAS.yaw__MraScas_2.value 	); //10
	GetUInt32(_payload,index,&index,&terminator 					); //11

	index = 0;
	mySCAS.left_MraScas_1.inj = GetBitFromUInt32(injectionWord, index++);
	mySCAS.left_MraScas_2.inj = GetBitFromUInt32(injectionWord, index++);
	mySCAS.rightMraScas_1.inj = GetBitFromUInt32(injectionWord, index++);
	mySCAS.rightMraScas_2.inj = GetBitFromUInt32(injectionWord, index++);
	mySCAS.fwd__MraScas_1.inj = GetBitFromUInt32(injectionWord, index++);
	mySCAS.fwd__MraScas_2.inj = GetBitFromUInt32(injectionWord, index++);
	mySCAS.yaw__MraScas_1.inj = GetBitFromUInt32(injectionWord, index++);
	mySCAS.yaw__MraScas_2.inj = GetBitFromUInt32(injectionWord, index++);


	hardover_jam[0]  = GetBitFromUInt32(injectionWord, index++);
	hardover_jam[4]  = GetBitFromUInt32(injectionWord, index++);
	hardover_jam[1]  = GetBitFromUInt32(injectionWord, index++);
	hardover_jam[5]  = GetBitFromUInt32(injectionWord, index++);
	hardover_jam[2]  = GetBitFromUInt32(injectionWord, index++);
	hardover_jam[6]  = GetBitFromUInt32(injectionWord, index++);
	hardover_jam[3]  = GetBitFromUInt32(injectionWord, index++);
	hardover_jam[7]  = GetBitFromUInt32(injectionWord, index++);

	stuck[0] = mySCAS.left_MraScas_1.inj;
	stuck[1] = mySCAS.left_MraScas_2.inj;
	stuck[2] = mySCAS.rightMraScas_1.inj;
	stuck[3] = mySCAS.rightMraScas_2.inj;
	stuck[4] = mySCAS.fwd__MraScas_1.inj;
	stuck[5] = mySCAS.fwd__MraScas_2.inj;
	stuck[6] = mySCAS.yaw__MraScas_1.inj;
	stuck[7] = mySCAS.yaw__MraScas_2.inj;
	inj[0]   = mySCAS.left_MraScas_1.value;
	inj[1]   = mySCAS.left_MraScas_2.value;
	inj[2]   = mySCAS.rightMraScas_1.value;
	inj[3]   = mySCAS.rightMraScas_2.value;
	inj[4]   = mySCAS.fwd__MraScas_1.value;
	inj[5]   = mySCAS.fwd__MraScas_2.value;
	inj[6]   = mySCAS.yaw__MraScas_1.value;
	inj[7]   = mySCAS.yaw__MraScas_2.value;

//	printf("header: %d \n", header			);
//	printf("rxMsgCounter: %d \n", rxMsgCounter			);
//	printf("terminator: %d \n", terminator			);
}


static int thread_1_count;
static int thread_2_count;

static void *thread_1(void *arg) {
	int box = 0;
	int layer_254_1 = 0;
	int layer_254_2 = 1;
	int layer_202 = 2;
	int layer_404 = 3;
    int i, ret;
//    float FREQ = 5000.0;
    uint32 datain;
//    struct timeval tv1, tv2;
//    double duration;
    double exc_Freq[DQ_AI254_CHAN];
    double exc_Amp[DQ_AI254_CHAN];
    double exc_Freq_2[DQ_AI254_CHAN];
    double exc_Amp_2[DQ_AI254_CHAN];
    uint32 simucl[] = {0,1,2,3};
    int simumodes[DQ_AI254_CHAN];
    int numSimuChannels;
    double ratio[DQ_AI254_CHAN];
    double ratio_2[DQ_AI254_CHAN];
    double lvdtSensitivity = 10.3; // sensitivity unit is V/V/mm
    double lvdtGain = 0.64;
    int currChannels[8] = {0,1,2,3,4,5,6,7};
    int numCurrChannels = 8;
    uint16 currData[8];
    double currFdata[8];
    uint32 clkEntries;
    DQSETCLK clkSet;
    float actualClkRate;
    float freq = 500.0;
    float Imax = 0.008;				// Maximum input current
    float Imin = -0.008;			// Minimum input current
//    float Lmax = 0.6796;			// Maximum ratio output(7mm)
//    float Lmin = -0.6796;			// Minimum ratio output(-7mm)
    float Lmax = 0.55;			// Maximum ratio output(6mm)
    float Lmin = -0.55;			// Minimum ratio output(-6mm)
//    float Lmax_working = 0.5;		// Maximum working ratio output
//    float Lmin_working = -0.5;		// Minimum working ratio output
    float lvdtCorrection = 0.97;     //Correction of emulator lvdt output voltage

    struct sockaddr_in addr[ARRAYSIZE(ip_addr)];
    int fd = 0;
    Byte UDPchArr[UDP_SENT_LEN];

    for (i = 0; i < ARRAYSIZE(ip_addr); i++) {
        /* set up destination address */
        addr[i].sin_family = AF_INET;
        addr[i].sin_addr.s_addr = inet_addr(ip_addr[i]);
        addr[i].sin_port=htons(UDP_SENDPORT);
    }

    UDP_OpenPort(&fd);
    //UDP_OpenPort_Broadcast(&fd,&addr,UDP_SENDPORT);

    DqInitDAQLib();

    signal(SIGINT, handler);

    numSimuChannels = sizeof(simucl)/sizeof(simucl[0]);

    // create timer with semaphore
    timer_create_Sem(1000000 / CYCLE_RATE);

    // open communication with IOM and receive IOM crucial identification data
    if ((ret = DqOpenIOM("127.0.0.1", DQ_UDP_DAQ_PORT, TIMEOUT_DELAY, &box, NULL)) < 0) {
        printf("Error %d Initializing Communication with IOM\n", ret);
        return -1;
    }

    // Set hysteresis (low is 20%, high is 80%)
    ret = DqAdv40xSetHyst(box, layer_404, 0xCC, 0x330);
    if(ret < 0) {
        printf("Error %d in setting up hysteresis\n", ret);
        goto finish_up;
    }

    // Configure gains and input mode here:
    // Or the channel number with DQ_LNCL_DIFF to acquire in differential mode
    // Or the channel number with DQ_LNCL_GAIN(G) to select the gain
    for(i=0; i<numCurrChannels; i++)
    {
    	currChannels[i] |= DQ_LNCL_DIFF;
    	currChannels[i] |= DQ_LNCL_GAIN(DQ_AI201_GAIN_10);
    }

    // Initial read to program channels
    if ((ret = DqAdv201Read(box, layer_202, numCurrChannels, (uint32*)currChannels, currData, currFdata)) < 0) {
    	printf("Error %d in DqAdv201Read()\n", ret);
    	goto finish_up;
    }
    // Calling DqAdv201Read() only read what's in the layer's input FIFO.
    // Calling DqAdv201Read faster than the speed at which the layer updates
    // its FIFO will return the same values multiple times.
    //
    // Calling DqCmdSetClock() specifies how often the layer transfers data from
    // the AD converters to its input FIFO.
    //
    //
    // Program scan clock (aka CL clock).
    // The function DqCmdSetClock can program clocks on several layers at once.
    // Here we only program one layer
    clkEntries = 1;
    clkSet.dev = layer_202 | DQ_LASTDEV; // last (ans only) device in the list
    clkSet.ss = DQ_SS0IN; // program input subsystem clock
    clkSet.clocksel = DQ_LN_CLKID_CLIN; // Program the scan clock, convert clock will be set automatically
    clkSet.frq = freq;

    if((ret = DqCmdSetClock(box, &clkSet, &actualClkRate, &clkEntries)) < 0) {
    	printf("Error %d in DqCmdSetClock()\n", ret);
    	goto finish_up;
    }

    while (!stop) {

    	// LVDT Check for each time step to work with one and two fcc.


    	// Configure each simulation channel
    	for(i=0; i<numSimuChannels; i++) {
    		WFMEASURE_254 param;
    		WFPRM_254 chan_a, chan_b;

    		// There are two possible ways to connect LVDT/RVDT simulated
    		// by an AI-254 to the LVDT reading device
    		// 4 wires: mode = DQ_AI254_MODE_SIM_4
    		// 5 wires: mode = DQ_AI254_MODE_SIM_5
    		simumodes[i] = DQ_AI254_MODE_SIM_5;

    		// Since we are simulating a LVDT, we need to receive and
    		// measure the excitation waveform supplied by the reading device
    		// Make sure the excitation is turned on before trying to measure it
    		param.changain = simucl[i];
    		param.clock = 0;
    		param.period_ms = 100;
    		param.s_e = 0;
    		param.uaz = 0;
    		param.uzb = 0;
    		param.zero = 0x8000;

    		if((ret = DqAdv254GetWFMeasurements(box, layer_254_1, 0,

    				&param, &chan_a, &chan_b)) < 0) {
    			printf("Error %d in DqAdv254GetWFMeasurements()\n", ret);
    			goto finish_up;
    		}

// test -> delete this
//    		chan_a.freq = 1000;

    		// Verify that we measured sane values
    		if ((chan_a.freq  < 400)||(chan_a.freq > 10000))
    		{
    			printf("Measured excitation frequencies are out of range\n");
    			isFCC1Open[i] = 0;
    			// goto finish_up;
    		}
    		else
    		{
    			isFCC1Open[i] = 1;
    		}

    		// Store excitation rate and amplitude,
    		// they will be needed later on to convert position
    		// to volts
    		exc_Freq[i] = chan_a.freq;
    		exc_Amp[i] = 2*chan_a.ampl*lvdtGain;

    		//printf("FCC_1-Simulated channel %d: Measured excitation waveform: %fVrms %fHz\n", DQ_LNCL_GETCHAN(simucl[i]), chan_a.ampl/(2*DQ_AI254_AMP2RMS), chan_a.freq);

    		// Program mode
    		if((ret = DqAdv254SetMode(box, layer_254_1,
    								  simucl[i],
    								  simumodes[i], 0, NULL,
    								  0.0, 1.0,
    								  chan_a.freq,
    								  chan_a.ampl)) < 0) {
    			printf("Error %d in DqAdv254SetMode()\n", ret);
    			goto finish_up;
    		}
    	}

    	// Enable configured channels
    	if((ret = DqAdv254Enable(box, layer_254_1, 0, 1, numSimuChannels, simucl)) < 0) {
    		printf("Error %d in DqAdv254Enable()\n", ret);
    		goto finish_up;
    	}

    	for(i=0; i<numSimuChannels; i++) {
    		WFMEASURE_254 param;
    		WFPRM_254 chan_a, chan_b;

    		// There are two possible ways to connect LVDT/RVDT simulated
    		// by an AI-254 to the LVDT reading device
    		// 4 wires: mode = DQ_AI254_MODE_SIM_4
    		// 5 wires: mode = DQ_AI254_MODE_SIM_5
    		simumodes[i] = DQ_AI254_MODE_SIM_5;

    		// Since we are simulating a LVDT, we need to receive and
    		// measure the excitation waveform supplied by the reading device
    		// Make sure the excitation is turned on before trying to measure it
    		param.changain = simucl[i];
    		param.clock = 0;
    		param.period_ms = 100;
    		param.s_e = 0;
    		param.uaz = 0;
    		param.uzb = 0;
    		param.zero = 0x8000;

    		if((ret = DqAdv254GetWFMeasurements(box, layer_254_2, 0,
    											&param, &chan_a, &chan_b)) < 0) {
    			printf("Error %d in DqAdv254GetWFMeasurements()\n", ret);
    			goto finish_up;
    		}

// test -> delete this
//    		chan_a.freq = 1000;

    		// Verify that we measured sane values
    		if ((chan_a.freq  < 400)||(chan_a.freq > 10000)) {
    			printf("Measured excitation frequencies are out of range\n");
    			isFCC2Open[i] = 0;
    			//goto finish_up;
    		}
    		else
    		{
    			isFCC2Open[i] = 1;
    		}

    		Fcc1OpenLVDTChannelsNumber = isFCC1Open[0] + isFCC1Open[1] + isFCC1Open[2] + isFCC1Open[3];
    		Fcc2OpenLVDTChannelsNumber = isFCC2Open[0] + isFCC2Open[1] + isFCC2Open[2] + isFCC2Open[3];

    		if (Fcc1OpenLVDTChannelsNumber != DQ_AI254_CHAN && Fcc2OpenLVDTChannelsNumber != DQ_AI254_CHAN)
    		{
    			// all FCC are not enabled
    			goto finish_up;
    		}

    		// Store excitation rate and amplitude,
    		// they will be needed later on to convert position
    		// to volts
    		exc_Freq_2[i] = chan_a.freq;
    		exc_Amp_2[i] = 2*chan_a.ampl*lvdtGain;

    		//printf("FCC_2-Simulated channel %d: Measured excitation waveform: %fVrms %fHz\n", DQ_LNCL_GETCHAN(simucl[i]), chan_a.ampl/(2*DQ_AI254_AMP2RMS), chan_a.freq);

    		// Program mode
    		if((ret = DqAdv254SetMode(box, layer_254_2,
    								  simucl[i],
    								  simumodes[i], 0, NULL,
    								  0.0, 1.0,
    								  chan_a.freq,
    								  chan_a.ampl)) < 0) {
    			printf("Error %d in DqAdv254SetMode()\n", ret);
    			goto finish_up;
    		}
    	}

    	// Enable configured channels
    	if((ret = DqAdv254Enable(box, layer_254_2, 0, 1, numSimuChannels, simucl)) < 0) {
    		printf("Error %d in DqAdv254Enable()\n", ret);
    		goto finish_up;
    	}



    	// cycle time measurement START
    	DqAdv40xWrite(box, layer_404, 0xFFFFFFFF);

    	thread_1_count++;
    	//,

    	DqAdv40xRead(box, layer_404, &datain);
    	for(i=0; i<numCurrChannels; i++) {
    		engaged[i] = datain & (1 << i);
    	}
    	//FCC2 = datain & (1 << 7);

    	// Get Current input
        DqAdv201Read(box, layer_202, numCurrChannels, (uint32*)currChannels, currData, currFdata);
        for(i=0; i<numCurrChannels; i++) {
//        	input[i] = currFdata[i]-0.01;
        	input[i] = currFdata[i];
        	//  current limit
        	if (input[i] > Imax) input[i] = Imax;
        	else if (input[i] < Imin) input[i] = Imin;
        }

    	// Run model
    	Compute();

//    	if(thread_1_count % 10 == 0)
    	printf("running...\n");

//        yk[0] = -0.00515;
//        yk[1] = 0.002575;

    	// Compute and convert simulated position
    	for (i = 0; i < numSimuChannels; i++) {
    		// get ratio
    		ratio[i] = yk[i]/lvdtSensitivity*1000*lvdtCorrection;

    		//if(FCC2) yk[3] = -1 * yk[3];

    		//  lvdt limit
    		if (ratio[i] > Lmax) ratio[i] = Lmax;
    		else if (ratio[i] < Lmin) ratio[i] = Lmin;
    	}

    	// Compute and convert simulated position -2
    	for (i = 0; i < numSimuChannels; i++) {
    		// get ratio
    		ratio_2[i] = yk[i+4]/lvdtSensitivity*1000*lvdtCorrection;

    		yk[7] = -1 * yk[7];

    		//  lvdt limit
    		if (ratio_2[i] > Lmax) ratio_2[i] = Lmax;
    		else if (ratio_2[i] < Lmin) ratio_2[i] = Lmin;
    	}
    	//printf("%f \n", ratio_2[3]);

    	// Sent position_1
    	if((ret = DqAdv254Write(box, layer_254_1, numSimuChannels, (uint32*)simucl, exc_Amp, ratio)) < 0) {
            printf("Error %d in DqAdv254Write()\n", ret);
            goto finish_up;
    	}

    	// Sent position_2
    	if((ret = DqAdv254Write(box, layer_254_2, numSimuChannels, (uint32*)simucl, exc_Amp_2, ratio_2)) < 0) {
            printf("Error %d in DqAdv254Write()\n", ret);
            goto finish_up;
    	}

    	//Send one message of every 10 cycle.
    	if(UDP_MessageCounter % 10 == 0)
    	{
    		// mm to % converter gains.
    		float yk0_sum = 1942.f;
    		float yk1_sum = 1942.f;
    		float yk2_sum = 1942.f;
    		float yk3_sum = 3884.f;

    		yk0_sum *= (-yk[0] + yk[4])/2.0; /*For scaling -+2.575mm to -+5%    */
    		yk1_sum *= (-yk[1] + yk[5])/2.0; /*For scaling -+2.575mm to -+5%    */
    		yk2_sum *= (-yk[2] + yk[6])/2.0; /*For scaling -+2.575mm to -+5%    */
    		yk3_sum *= (-yk[3] + yk[7])/2.0; /*For scaling -+2.575mm to -+10%   */
            // sent data for ParPC
            int offset=0;
            SetUInt32InByteArray(UDPchArr,UDP_SENT_LEN,&offset,UDP_MessageCounter);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,input[0]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,yk[0]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,input[1]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,yk[1]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,input[2]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,yk[2]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,input[3]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,yk[3]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,input[4]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,yk[4]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,input[5]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,yk[5]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,input[6]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,yk[6]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,input[7]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,yk[7]);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,yk0_sum); //SCAS Sum output
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,yk1_sum);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,yk2_sum);
            SetFloatInByteArray(UDPchArr,UDP_SENT_LEN,&offset,yk3_sum);
    	    for (i = 0; i < ARRAYSIZE(ip_addr); i++) {
    			// send UDP packet
    			UDP_Send(fd,addr[i],UDPchArr,UDP_SENT_LEN);
    	    }
    	}

		UDP_MessageCounter ++;
    	// cycle time measurement STOP
    	DqAdv40xWrite(box, layer_404, 0x00000000);

        // wait for next cycle
    	//printf("counter %d \n", thread_1_count);
        //wait_period(&info);
        sem_wait(pSem);
    }


finish_up:
	// Disable channels
    if((ret = DqAdv254Enable(box, layer_254_1, 0, 0, numSimuChannels, simucl)) < 0) {
        printf("Error %d in DqAdv254Enable()\n", ret);
    }
    if((ret = DqAdv254Enable(box, layer_254_2, 0, 0, numSimuChannels, simucl)) < 0) {
        printf("Error %d in DqAdv254Enable()\n", ret);
    }

    if (box) {
       DqCloseIOM(box);
    }

    //sem_destroy(pSem);
    DqCleanUpDAQLib();

    if (ret < 0) {
        return -1;
    } else {
        return 0;
    }

}

static void *thread_2(void *arg)
{
	//struct periodic_info info;

    struct sockaddr_in addr2, addr3;
    int fd2;
    socklen_t sLen;
    Byte UDPchArr2[UDP_RECV_LEN];

    int recvLen = 0;

    // open UDP receive port
    fd2 = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    memset(&addr2, 0, sizeof(addr2));
    /* set up address */
    addr2.sin_family = AF_INET;
    addr2.sin_addr.s_addr = htonl(INADDR_ANY);
    addr2.sin_port = htons(UDP_RECVPORT);
    bind(fd2, (struct sockaddr *)&addr2, sizeof(addr2));
    sLen = sizeof(addr2);

    signal(SIGINT, handler);

	while (!stop) {
		thread_2_count++;

    	recvLen = recvfrom(fd2, UDPchArr2, UDP_RECV_LEN, 0, (struct sockaddr *)&addr3, &sLen);
		if(recvLen < 0){
			perror("recvfrom");
		}
		if(recvLen == UDP_RECV_LEN){
			//printf("*UDP_HandleRcvdPacket-recvLen: %d \n", recvLen);
			UDP_HandleRcvdPacket(UDPchArr2, 0);
		}

		// !!!it is commented. Since, it should be blocking!!!
		//wait_period(&info);
	}
	return NULL;
}

int main(int argc, char *argv[])
{
	pthread_t t_1;
	pthread_t t_2;
	sigset_t alarm_sig;
	int i;

	printf("Periodic threads using POSIX timers\n");

	/* Block all real time signals so they can be used for the timers.
	   Note: this has to be done in main() before any threads are created
	   so they all inherit the same mask. Doing it later is subject to
	   race conditions */
	sigemptyset(&alarm_sig);
	for (i = SIGRTMIN; i <= SIGRTMAX; i++)
		sigaddset(&alarm_sig, i);
	sigprocmask(SIG_BLOCK, &alarm_sig, NULL);

	pthread_create(&t_1, NULL, thread_1, NULL);
	pthread_create(&t_2, NULL, thread_2, NULL);

	// sleep(1000000);
	
	pthread_join(t_1, NULL);
	pthread_join(t_2, NULL);

	printf("Thread 1 %d iterations\n", thread_1_count);
	printf("Thread 2 %d iterations\n", thread_2_count);
	return 0;
}
