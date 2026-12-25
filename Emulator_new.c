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
#include "math.h"

#include "PDNA.h"
#include "DataConversion.h"
#include "ClosedLoopData.h"

#define TIMEOUT_DELAY   2000    // milliseconds

#define THREAD_1_PERIOD	1  		// 1st thread period in ms (millisecond)
#define THREAD_2_PERIOD	100  	// 2nd thread period in ms (millisecond)
#define CYCLE_RATE		(1000/THREAD_1_PERIOD) // program cycle rate in 1 second (... Hz)
#define ARRAYSIZE(x)  (sizeof(x)/sizeof(*(x)))

#define UDP_TX_BUFFER_SIZE	84
#define UDP_DEST_PORT		27002
#define UDP_LOCAL_PORT		27001
#define UDP_RX_BUFFER_SIZE	(12*4)

// debugger_4, dts_pc, debugger_2, sdya_plant
const char* target_ip_strings[] = { "192.168.1.185",  "192.168.1.194", "192.168.1.180", "192.168.1.195" };

struct timespec starttime;
struct timespec endtime;

// Model Variables
float EHVS_CMD[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};	// model input
unsigned int SOV_CMD[8] = {0,0,0,0,0,0,0,0};			// SCAS SOV enables
unsigned int stuck[8] = {0,0,0,0,0,0,0,0};				// SCAS stuck flag
unsigned int hardover_jam[8] = {0,0,0,0,0,0,0,0};

float x1k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//
float x2k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//
float x3k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//
float x4k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//
float x5k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//
float x6k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//
float x7k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//
float x8k[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		//

float yk[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		// model output
float inj[8] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};		// injected values

// Model Constants
float pi = 3.1415926536;	// pi
float La = 0.68;				// actuator half stroke [Vrms] // 0.6796 // g�kbey 0.5 // onton 0.68
float Iv = 0.008;			// EHSV rated current [A]

unsigned int iter = 1;
unsigned int num_of_actuator = 8;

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
	int semval;

	if (sem_getvalue(pSem, &semval) == 0)
	{
		if (semval < 1){
			sem_post(pSem);
		}
	}

//	printf("pSem value: %d\n", semval);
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

	/* timer to expire after ... microsec and ... sec */
	timer.it_value.tv_sec = 0;
	timer.it_value.tv_usec = interval_usec;
	/*... and every ... microsec and ... sec */
	timer.it_interval.tv_sec = 0;
	timer.it_interval.tv_usec = interval_usec;
	/* start real timer */
	setitimer(ITIMER_REAL, &timer, NULL);

	return 1;
}

// ************ UDP ************
uint32 UDP_MessageCounter;

int UDP_OpenPort(int *m_file_descriptor)
{
    int ret;
    int opt = 1;

    if ((*m_file_descriptor = socket(AF_INET, SOCK_DGRAM, PF_PACKET)) < 0) // son arg�man PF_PACKET yerine 0(varsay�lan) yap�labilir.
    {
        perror("socket");
        exit(1);
    }

    if ((ret = setsockopt(*m_file_descriptor, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt))) < 0)
    {
        perror("setsockopt");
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

//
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

void Compute(void) {
	int i;
	float x1k_curr, x2k_curr, x3k_curr;
	for (i = 0; i < num_of_actuator; i++) {
		if(stuck[i] == 0 && SOV_CMD[i] == 0)
		{
				x1k[i] = 0.0;
				x2k[i] = 0.0;
				x3k[i] = 0.0;
				yk[i] = 0.0;
		}
		else if(stuck[i] == 0 && SOV_CMD[i] != 0)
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
				yk[i] = C11*x1k[i] + C12*x2k[i] + C13*x3k[i] + D11*(EHVS_CMD[i]/2.0 - 0.0005);

				yk[i] = yk[i] / 0.5 * 0.68;

				//Assign current states
				x1k_curr = x1k[i] ;
				x2k_curr = x2k[i] ;
				x3k_curr = x3k[i] ;

				// next step values
				x1k[i] = A11*x1k_curr + A12*x2k_curr + A13*x3k_curr + B11*(EHVS_CMD[i]/2.0 - 0.0005);
				x2k[i] = A21*x1k_curr + A22*x2k_curr + A23*x3k_curr + B21*(EHVS_CMD[i]/2.0 - 0.0005);
				x3k[i] = A31*x1k_curr + A32*x2k_curr + A33*x3k_curr + B31*(EHVS_CMD[i]/2.0 - 0.0005);
			}
		}
		else if(stuck[i] != 0 && (hardover_jam[i] != 0 || (hardover_jam[i] == 0 && SOV_CMD[i] != 0)))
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

//	printf("header: %d \n", header);
//	printf("rxMsgCounter: %d \n", rxMsgCounter);
//	printf("terminator: %d \n", terminator);
}

static int thread_1_count;
//static int thread_2_count;

static void *thread_1(void *arg) {
	int Cube_handle = 0;

	// Layer positions from top to the bottom of the Cube
	int layer_254_1 = 0;
	int layer_254_2 = 1;
	int layer_202 = 2;
	int layer_404 = 3;

    int i, ret;
    int sim_modes[DQ_AI254_CHAN];	// Simulation modes of 254 layers
    uint32 SCAS_1_LVDT_channels[] = {0,1,2,3};	// SCAS Simulation Channels
    uint32 SCAS_2_LVDT_channels[] = {0,1,2,3};	// SCAS Simulation Channels
    int num_of_SCAS_1_LVDT_channels = 4;
    int num_of_SCAS_2_LVDT_channels = 4;
    int EHVS_channels[8] = {0,1,2,3,4,5,6,7};
    int num_of_EHVS_channels = 8;

    uint32 SOV_CMD_IN; // SOV Enables
    double LVDT_exc_freq_fcc1[DQ_AI254_CHAN]; 	// SCAS-1 LVDT Excitation Voltage Frequency
    double LVDT_exc_ampl_fcc1[DQ_AI254_CHAN]; 	// SCAS-1 LVDT Excitation Voltage Amplitude
    double LVDT_exc_freq_fcc2[DQ_AI254_CHAN];	// SCAS-2 LVDT Excitation Voltage Frequency
    double LVDT_exc_ampl_fcc2[DQ_AI254_CHAN]; 	// SCAS-2 LVDT Excitation Voltage Amplitude
    double LVDT_simulated_position_FCC1[DQ_AI254_CHAN];
    double LVDT_simulated_position_FCC2[DQ_AI254_CHAN];
    double LVDT_sensitivity = 10.3; // sensitivity unit is V/V/mm (10.3)
    double LVDT_gain = 0.64; // (0.64)
    uint16 EHVS_CMD_IN_bData[8];
    double EHVS_CMD_IN_fData[8];

    uint32 clk_entries;
    DQSETCLK clk_set;
    float actual_clk_rate;
    float clock_freq = 1000.0;
    float EHVS_Imax = 0.008;		// Maximum EHVS input current
    float EHVS_Imin = -0.008;		// Minimum EHVS input current

    // Lmax 0.55: 6mm, Lmax 0.6796: 7mm
    float LVDT_MAX_POSITION = 0.55;	// Maximum simulated LVDT position(6mm)
    float LVDT_MIN_POSITION = -0.55;// Minimum simulated LVDT position(-6mm)
    float lvdtCorrection = 0.97;	// Correction of emulator lvdt output voltage

    // Excitation-check
    bool excitation_on = false;
    bool fcc1_on = false;
    bool fcc2_on = false;
    int fcc1_excitation_channel_count = 0;
    int fcc2_excitation_channel_count = 0;

    // -*-*- MAIN ...
    num_of_SCAS_1_LVDT_channels = ARRAYSIZE(SCAS_1_LVDT_channels);
    num_of_SCAS_2_LVDT_channels = ARRAYSIZE(SCAS_2_LVDT_channels);
    // ... MAIN -*-*-

    // -*-*- UDP Configurations ...
    struct sockaddr_in target_sock_addrs[ARRAYSIZE(target_ip_strings)];
    int udp_socket_fd = 0;	// file descriptor
    Byte tx_buffer[UDP_TX_BUFFER_SIZE];

    for (i = 0; i < ARRAYSIZE(target_ip_strings); i++) {
        /* set up destination address */
        target_sock_addrs[i].sin_family = AF_INET; // IPv4
        target_sock_addrs[i].sin_addr.s_addr = inet_addr(target_ip_strings[i]);
        target_sock_addrs[i].sin_port=htons(UDP_DEST_PORT);
    }

    UDP_OpenPort(&udp_socket_fd);
    // ... UDP Configurations -*-*-

    // -*-*- UEIPAC Configurations ...
    DqInitDAQLib();

    signal(SIGINT, handler);

    if ((ret = DqOpenIOM("127.0.0.1", DQ_UDP_DAQ_PORT, TIMEOUT_DELAY, &Cube_handle, NULL)) < 0) {
        printf("Error %d Initializing Communication with IOM\n", ret);
        return 0;
    }
    // ... UEIPAC Configurations -*-*-

    // -*-*- Layer 404 Configurations ...
    /* Set hysteresis (low is 20%, high is 80%) */
    ret = DqAdv40xSetHyst(Cube_handle, layer_404, 0xCC, 0x330);
    if(ret < 0) {
        printf("Error %d in setting up hysteresis\n", ret);
        goto finish_up;
    }
    // ... Layer 404 Configurations -*-*-

    // -*-*- Layer 202 Configurations ...
    for(i=0; i<num_of_EHVS_channels; i++)
    {
    	EHVS_channels[i] |= DQ_LNCL_DIFF;
    	EHVS_channels[i] |= DQ_LNCL_GAIN(DQ_AI202_GAIN_100);
    }

    // Initial read to program channels
    if ((ret = DqAdv202Read(Cube_handle, layer_202, num_of_EHVS_channels, (uint32*)EHVS_channels, EHVS_CMD_IN_bData, EHVS_CMD_IN_fData)) < 0) {
    	printf("Error %d in DqAdv201Read()\n", ret);
    	goto finish_up;
    }

    clk_entries = 1;
    clk_set.dev = layer_202 | DQ_LASTDEV; // last (ans only) device in the list
    clk_set.ss = DQ_SS0IN; // program input subsystem clock
    clk_set.clocksel = DQ_LN_CLKID_CLIN; // Program the scan clock, convert clock will be set automatically
    clk_set.frq = clock_freq;

    if((ret = DqCmdSetClock(Cube_handle, &clk_set, &actual_clk_rate, &clk_entries)) < 0) {
    	printf("Error %d in DqCmdSetClock()\n", ret);
    	goto finish_up;
    }
    // ... Layer 202 Configurations -*-*-

    while(!excitation_on){
    	if(!fcc1_on){
			for(i=0; i<num_of_SCAS_1_LVDT_channels; i++) {
				WFMEASURE_254 param;
				WFPRM_254 chan_a, chan_b;

				// There are two possible ways to connect LVDT/RVDT simulated
				// by an AI-254 to the LVDT reading device
				// 4 wires: mode = DQ_AI254_MODE_SIM_4
				// 5 wires: mode = DQ_AI254_MODE_SIM_5
				sim_modes[i] = DQ_AI254_MODE_SIM_5;

				// Since we are simulating a LVDT, we need to receive and
				// measure the excitation waveform supplied by the reading device
				// Make sure the excitation is turned on before trying to measure it
				param.changain = SCAS_1_LVDT_channels[i];
				param.clock = 0;
				param.period_ms = 1;
				param.s_e = 0;
				param.uaz = 0;
				param.uzb = 0;
				param.zero = 0x8000;

				if((ret = DqAdv254GetWFMeasurements(Cube_handle, layer_254_1, i,
													&param, &chan_a, &chan_b)) < 0) {
					printf("Error %d in DqAdv254GetWFMeasurements()\n", ret);
					goto finish_up;
				}

				// open channel test
//				if(i > -1 && i < 4)
//					chan_a.freq = 500;

				// Verify that we measured sane values
				if ((chan_a.freq  < 400)||(chan_a.freq > 3000))
				{
					printf("S-1 ch-%d frequency is out of range\n", i);
					fcc1_excitation_channel_count = 0;
					break;
				}
				else{
					printf("S-1 ch-%d passed -> ", i);
				}

				// Store excitation rate and amplitude,
				// they will be needed later on to convert position to volts
				LVDT_exc_freq_fcc1[i] = chan_a.freq;
				LVDT_exc_ampl_fcc1[i] = 2*chan_a.ampl*LVDT_gain;

				printf("%fVrms %fHz\n", chan_a.ampl/(2*DQ_AI254_AMP2RMS), chan_a.freq);

				// Program mode
				if((ret = DqAdv254SetMode(Cube_handle, layer_254_1,
										  SCAS_1_LVDT_channels[i],
										  sim_modes[i], 0, NULL,
										  0.0, 1.0,
										  chan_a.freq,
										  chan_a.ampl)) < 0) {
					printf("Error %d in DqAdv254SetMode()\n", ret);
					goto finish_up;
				}

				fcc1_excitation_channel_count++;
			}

			if(fcc1_excitation_channel_count == 4){
				if((ret = DqAdv254Enable(Cube_handle, layer_254_1, 0, 1, num_of_SCAS_1_LVDT_channels, SCAS_1_LVDT_channels)) < 0) {
					printf("Error %d in DqAdv254Enable()\n", ret);
					goto finish_up;
				}
				fcc1_on = true;
			}
		}

		if(!fcc2_on){
			for(i=0; i<num_of_SCAS_2_LVDT_channels; i++) {
				WFMEASURE_254 param;
				WFPRM_254 chan_a, chan_b;

				// There are two possible ways to connect LVDT/RVDT simulated
				// by an AI-254 to the LVDT reading device
				// 4 wires: mode = DQ_AI254_MODE_SIM_4
				// 5 wires: mode = DQ_AI254_MODE_SIM_5
				sim_modes[i] = DQ_AI254_MODE_SIM_5;

				// Since we are simulating a LVDT, we need to receive and
				// measure the excitation waveform supplied by the reading device
				// Make sure the excitation is turned on before trying to measure it
				param.changain = SCAS_2_LVDT_channels[i];
				param.clock = 0;
				param.period_ms = 1;
				param.s_e = 0;
				param.uaz = 0;
				param.uzb = 0;
				param.zero = 0x8000;

				if((ret = DqAdv254GetWFMeasurements(Cube_handle, layer_254_2, i,
													&param, &chan_a, &chan_b)) < 0) {
					printf("Error %d in DqAdv254GetWFMeasurements()\n", ret);
					goto finish_up;
				}

				// open channel test
//				if(i > -1 && i < 4)
//					chan_a.freq = 500;

				// Verify that we measured sane values
				if ((chan_a.freq  < 400)||(chan_a.freq > 3000))
				{
					printf("S-2 ch-%d frequency is out of range\n", i);
					fcc2_excitation_channel_count = 0;
					break;
				}
				else{
					printf("S-2 ch-%d passed -> ", i);
				}

				// Store excitation rate and amplitude,
				// they will be needed later on to convert position to volts
				LVDT_exc_freq_fcc2[i] = chan_a.freq;
				LVDT_exc_ampl_fcc2[i] = 2*chan_a.ampl*LVDT_gain;

				printf("%fVrms %fHz\n", chan_a.ampl/(2*DQ_AI254_AMP2RMS), chan_a.freq);

				// Program mode
				if((ret = DqAdv254SetMode(Cube_handle, layer_254_2,
										  SCAS_2_LVDT_channels[i],
										  sim_modes[i], 0, NULL,
										  0.0, 1.0,
										  chan_a.freq,
										  chan_a.ampl)) < 0) {
					printf("Error %d in DqAdv254SetMode()\n", ret);
					goto finish_up;
				}

				fcc2_excitation_channel_count++;
			}

			if(fcc2_excitation_channel_count == 4){
				if((ret = DqAdv254Enable(Cube_handle, layer_254_2, 0, 1, num_of_SCAS_2_LVDT_channels, SCAS_2_LVDT_channels)) < 0) {
					printf("Error %d in DqAdv254Enable()\n", ret);
					goto finish_up;
				}
				fcc2_on = true;
			}
		}

		if(fcc1_on && fcc2_on){
			excitation_on = true;
		}
    }

    // create timer with semaphore
	timer_create_Sem(THREAD_1_PERIOD * 1000); // converts value to milliseconds.

    while (!stop) {
    	// cycle time measurement START
    	DqAdv40xWrite(Cube_handle, layer_404, 0xFFFFFFFF);

    	DqAdv40xRead(Cube_handle, layer_404, &SOV_CMD_IN);
    	for(i=0; i<num_of_EHVS_channels; i++) {
    		SOV_CMD[i] = SOV_CMD_IN & (1 << i);
    	}

    	// Get Current input
        DqAdv201Read(Cube_handle, layer_202, num_of_EHVS_channels, (uint32*)EHVS_channels, EHVS_CMD_IN_bData, EHVS_CMD_IN_fData);
        for(i=0; i<num_of_EHVS_channels; i++) {
        	EHVS_CMD[i] = EHVS_CMD_IN_fData[i];
        	//  current limit
        	if (EHVS_CMD[i] > EHVS_Imax) EHVS_CMD[i] = EHVS_Imax;
        	else if (EHVS_CMD[i] < EHVS_Imin) EHVS_CMD[i] = EHVS_Imin;
        }

    	// Run model
    	Compute();

    	// Compute and convert simulated position
    	for (i = 0; i < num_of_SCAS_1_LVDT_channels; i++) {
    		// get ratio
    		LVDT_simulated_position_FCC1[i] = yk[i] / LVDT_sensitivity * 1000 * lvdtCorrection;

    		//  lvdt limit
    		if (LVDT_simulated_position_FCC1[i] > LVDT_MAX_POSITION) LVDT_simulated_position_FCC1[i] = LVDT_MAX_POSITION;
    		else if (LVDT_simulated_position_FCC1[i] < LVDT_MIN_POSITION) LVDT_simulated_position_FCC1[i] = LVDT_MIN_POSITION;
    	}

    	// Compute and convert simulated position -2
    	for (i = 0; i < num_of_SCAS_2_LVDT_channels; i++) {
    		// get ratio
    		LVDT_simulated_position_FCC2[i] = yk[i+4] / LVDT_sensitivity * 1000 * lvdtCorrection;
    		yk[7] = -1 * yk[7]; // why seventh scas's model output multiplied by -1

    		//  lvdt limit
    		if (LVDT_simulated_position_FCC2[i] > LVDT_MAX_POSITION) LVDT_simulated_position_FCC2[i] = LVDT_MAX_POSITION;
    		else if (LVDT_simulated_position_FCC2[i] < LVDT_MIN_POSITION) LVDT_simulated_position_FCC2[i] = LVDT_MIN_POSITION;
    	}


		// Sent position_1
		if((ret = DqAdv254Write(Cube_handle, layer_254_1, num_of_SCAS_1_LVDT_channels, (uint32*)SCAS_1_LVDT_channels, LVDT_exc_ampl_fcc1, LVDT_simulated_position_FCC1)) < 0) {
			printf("Error %d in DqAdv254Write()\n", ret);
			goto finish_up;
		}

		// Sent position_2
		if((ret = DqAdv254Write(Cube_handle, layer_254_2, num_of_SCAS_2_LVDT_channels, (uint32*)SCAS_2_LVDT_channels, LVDT_exc_ampl_fcc2, LVDT_simulated_position_FCC2)) < 0) {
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
            SetUInt32InByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,UDP_MessageCounter);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,EHVS_CMD[0]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,yk[0]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,EHVS_CMD[1]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,yk[1]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,EHVS_CMD[2]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,yk[2]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,EHVS_CMD[3]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,yk[3]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,EHVS_CMD[4]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,yk[4]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,EHVS_CMD[5]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,yk[5]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,EHVS_CMD[6]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,yk[6]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,EHVS_CMD[7]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,yk[7]);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,yk0_sum); //SCAS Sum output
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,yk1_sum);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,yk2_sum);
            SetFloatInByteArray(tx_buffer,UDP_TX_BUFFER_SIZE,&offset,yk3_sum);
    	    for (i = 0; i < ARRAYSIZE(target_ip_strings); i++) {
    			// send UDP packet
    			UDP_Send(udp_socket_fd,target_sock_addrs[i],tx_buffer,UDP_TX_BUFFER_SIZE);
    	    }
    	}

		UDP_MessageCounter ++;

    	// cycle time measurement STOP
    	DqAdv40xWrite(Cube_handle, layer_404, 0x00000000);

    	thread_1_count++;

        sem_wait(pSem);
    }

finish_up:
	// Disable channels
    if((ret = DqAdv254Enable(Cube_handle, layer_254_1, 0, 0, num_of_SCAS_1_LVDT_channels, SCAS_1_LVDT_channels)) < 0) {
        printf("Error %d in DqAdv254Enable()\n", ret);
    }
    if((ret = DqAdv254Enable(Cube_handle, layer_254_2, 0, 0, num_of_SCAS_2_LVDT_channels, SCAS_2_LVDT_channels)) < 0) {
        printf("Error %d in DqAdv254Enable()\n", ret);
    }

    if (Cube_handle) {
       DqCloseIOM(Cube_handle);
    }

    DqCleanUpDAQLib();

    if (ret < 0) {
        return 0;
    } else {
        return 0;
    }

}

static void *thread_2(void *arg)
{
    struct sockaddr_in addr2, addr3;
    int fd2;
    socklen_t sLen;
    Byte UDPchArr2[UDP_RX_BUFFER_SIZE];

    int recvLen = 0;

    // open UDP receive port
    fd2 = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    memset(&addr2, 0, sizeof(addr2));
    /* set up address */
    addr2.sin_family = AF_INET;
    addr2.sin_addr.s_addr = htonl(INADDR_ANY);
    addr2.sin_port = htons(UDP_LOCAL_PORT);
    bind(fd2, (struct sockaddr *)&addr2, sizeof(addr2));
    sLen = sizeof(addr2);

    signal(SIGINT, handler);

	while (!stop) {
//		thread_2_count++;

    	recvLen = recvfrom(fd2, UDPchArr2, UDP_RX_BUFFER_SIZE, 0, (struct sockaddr *)&addr3, &sLen);
		if(recvLen < 0){
			perror("recvfrom");
		}
		if(recvLen == UDP_RX_BUFFER_SIZE){
			UDP_HandleRcvdPacket(UDPchArr2, 0);
		}
	}
	return 0;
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
	// SIGRTMIN=34, SIGRTMAX=64
	sigemptyset(&alarm_sig);
	for (i = SIGRTMIN; i <= SIGRTMAX; i++)
		sigaddset(&alarm_sig, i);

	sigprocmask(SIG_BLOCK, &alarm_sig, NULL);

	pthread_create(&t_1, NULL, thread_1, NULL);
	pthread_create(&t_2, NULL, thread_2, NULL);

	pthread_join(t_1, NULL);
	pthread_join(t_2, NULL);

	return 0;
}
