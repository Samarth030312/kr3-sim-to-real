/*
 * KUKA RSI (Robot Sensor Interface) Ethernet protocol - C11, allocation free.
 *
 * The KR C4 is the clock: every RSI cycle (4 ms or 12 ms) it sends a state packet
 *
 *   <Rob Type="KUKA">
 *     <RIst X=".." Y=".." Z=".." A=".." B=".." C=".."/>      actual Cartesian pose  [mm, deg]
 *     <RSol X=".." .../>                                     commanded Cartesian pose
 *     <AIPos A1=".." A2=".." A3=".." A4=".." A5=".." A6=".."/>  actual axis values  [deg]
 *     <ASPos A1=".." .../>                                   commanded axis values [deg]
 *     <Delay D="0"/>                                         late packets seen by the KR C4
 *     <IPOC>123456</IPOC>                                    cycle timestamp to echo
 *   </Rob>
 *
 * and the client must answer before the next cycle with
 *
 *   <Sen Type="ImFree"><AK A1=".." ... A6=".."/><IPOC>123456</IPOC></Sen>
 *
 * optionally with <Stop>0 or 1</Stop> before <AK>; the driver leaves it out (ROS-Industrial format)
 *
 * AK is the absolute axis correction [deg] relative to the position at RSI start
 * (RSI object AXISCORR in absolute mode, as used by the ROS-Industrial RSI interface).
 * Element and attribute order and whitespace are free; unknown elements are ignored.
 * All functions take explicit buffer lengths and never read past them.
 */
#ifndef KR3_RSI_RSI_PROTOCOL_H_
#define KR3_RSI_RSI_PROTOCOL_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RSI_NUM_AXES 6
#define RSI_MAX_PACKET 1024
/* sanity bound for any numeric field (mm / deg); larger values are treated as corrupt */
#define RSI_MAX_ABS_VALUE 1.0e6

/* result codes */
#define RSI_OK 0
#define RSI_ERR_ARG (-1)        /* NULL pointer / zero length / capacity too small */
#define RSI_ERR_ROOT (-2)       /* missing or unterminated root element */
#define RSI_ERR_MISSING (-3)    /* a required element/attribute is missing */
#define RSI_ERR_VALUE (-4)      /* a number could not be parsed or is out of bounds */
#define RSI_ERR_TOO_LONG (-5)   /* packet longer than RSI_MAX_PACKET */

/* rsi_state_t.present flags */
#define RSI_HAS_RIST 0x01u
#define RSI_HAS_RSOL 0x02u
#define RSI_HAS_AIPOS 0x04u
#define RSI_HAS_ASPOS 0x08u
#define RSI_HAS_DELAY 0x10u
#define RSI_HAS_IPOC 0x20u

typedef struct
{
  double rist[RSI_NUM_AXES];   /* X Y Z [mm] A B C [deg] */
  double rsol[RSI_NUM_AXES];
  double aipos[RSI_NUM_AXES];  /* A1..A6 [deg] */
  double aspos[RSI_NUM_AXES];
  long delay;
  uint64_t ipoc;
  unsigned present;
} rsi_state_t;

typedef struct
{
  double ak[RSI_NUM_AXES];     /* absolute axis correction [deg] */
  int stop;                    /* > 0: <Stop>1</Stop>, 0: <Stop>0</Stop>, < 0: no <Stop> element
                                  (the ROS-Industrial wire format, used by the driver) */
  uint64_t ipoc;
} rsi_command_t;

/* Controller -> client. Requires <AIPos> (all six axes) and <IPOC>. */
int rsi_parse_state(const char * buf, size_t len, rsi_state_t * out);

/* Client -> controller. Returns the packet length (excluding NUL) or a negative error.
 * sen_type is the Type attribute configured in the controller's RSI Ethernet XML. */
int rsi_build_command(char * buf, size_t cap, const char * sen_type, const rsi_command_t * cmd);

/* Simulator side: controller state -> packet, packet -> command. */
int rsi_build_state(char * buf, size_t cap, const rsi_state_t * s);
/* Requires <AK> (all six axes) and <IPOC>; <Stop> is optional (default 0). */
int rsi_parse_command(const char * buf, size_t len, rsi_command_t * out);

const char * rsi_strerror(int code);

#ifdef __cplusplus
}
#endif

#endif  /* KR3_RSI_RSI_PROTOCOL_H_ */
