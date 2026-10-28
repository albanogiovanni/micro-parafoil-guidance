#ifndef QDLDL_TYPES_H
# define QDLDL_TYPES_H

# ifdef __cplusplus
extern "C" {
# endif /* ifdef __cplusplus */

#include <limits.h> //for the QDLDL_INT_TYPE_MAX

// Pre-generated for parafoil_guidance (upstream generates it with CMake from
// configure/qdldl_types.h.in): 32-bit int indices and float values.

// QDLDL integer and float types

typedef int    QDLDL_int;   /* for indices */
typedef float  QDLDL_float; /* for numerical values  */
typedef unsigned char   QDLDL_bool;  /* for boolean values  */

//Maximum value of the signed type QDLDL_int.
#define QDLDL_INT_MAX INT_MAX

/*
 * Configuration options
 */

/* When defined, QDLDL is using floats instead of doubles */
#define QDLDL_FLOAT

# ifdef __cplusplus
}
# endif /* ifdef __cplusplus */

#endif /* ifndef QDLDL_TYPES_H */
