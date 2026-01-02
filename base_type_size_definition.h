#ifndef _BASE_TYPE_SIZE_DEFINITION
#define _BASE_TYPE_SIZE_DEFINITION

#include <stdbool.h>

#define NULL_PTR 0x00000000


typedef void VOID, *PVOID;
typedef unsigned char UINT8, *PUINT8;
typedef char INT8, *PINT8;
typedef unsigned short UINT16, *PUINT16;
typedef short INT16, *PINT16;
typedef unsigned int UINT32, *PUINT32;
typedef int INT32, *PINT32;
typedef unsigned long long UINT64, *PUINT64;
typedef long long INT64, *PINT64;

typedef float F32,*PF32;
typedef double F64, *PF64;

typedef bool BOOL;
#ifndef FALSE
#define FALSE false
#define TRUE true
#endif


#endif //_BASE_TYPE_SIZE_DEFINITION