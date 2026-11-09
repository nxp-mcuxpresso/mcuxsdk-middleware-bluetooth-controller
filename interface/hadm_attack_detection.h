/*
 * Copyright 2026 NXP
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */

#ifndef __HADM_ATTACK_DETECTION_H__
#define __HADM_ATTACK_DETECTION_H__


#if defined(gHadmAttackDetectionEnable_d) && (gHadmAttackDetectionEnable_d > 0)

/*******************************************************************************
 * API
 ******************************************************************************/
void    hadm_attack_detection_update_nadm(uint8_t* data, uint16_t len);
uint8_t hadm_attack_detection_init(void);

#if ((defined(DEBUG_AM_ATTACK_PRINT_DFT) && (DEBUG_AM_ATTACK_PRINT_DFT > 0)) || (defined(DEBUG_AM_ATTACK_PRINT_IQ) && (DEBUG_AM_ATTACK_PRINT_IQ > 0)))
void printf_am_attack_task();
#endif

/*********************************************************************
 *        Configuration check
 *********************************************************************/
#if (defined(DEBUG_AM_ATTACK_PRINT_DFT) && (DEBUG_AM_ATTACK_PRINT_DFT > 0)) && (defined(DEBUG_AM_ATTACK_PRINT_IQ) && (DEBUG_AM_ATTACK_PRINT_IQ > 0))
#error "DEBUG_AM_ATTACK_PRINT_DFT and DEBUG_AM_ATTACK_PRINT_IQ cannot be enabled simultaneously"
#endif

/*********************************************************************
 *        FIFO Utility Helper Functions and Macros
 *********************************************************************/
/** @file
 *
 * @brief Implementation of a FIFO
 *
 * This modules implements a fixed-size FIFO data structure and its accessors. The FIFO is split into a metadata
 * structure and the actual data structure.
 *
 * The FIFO is defined and accessed entirely through macros. Due to MISRA-C limitations, it has to be used
 * according to the following patterns.
 *
 * The application shall declare a structure of type ::hadm_fifo_metadata_t called @c foo and initialise it with FIFO_Init(),
 * and it shall declare an array of the wanted type called @c fooElements. Failing to declare the latter with the
 * correct name will lead to unknown symbol errors.
 *
 * To push an element @c element into the FIFO, first check if there is still room. If the FIFO is supposed to be
 * large enough never to be full, this should be asserted, as in the following example.
 *
 * @code
 * bar_t element = ...;
 * assert(!FIFO_IS_FULL_E(foo));
 * FIFO_PUSH_E(foo, element);
 * @endcode
 *
 * To get an element from the FIFO, first check if it is not empty. Also, a variable is needed for the element.
 *
 * @code
 * if (!FIFO_IS_EMPTY_E(foo))
 * {
 *     bar_t element;
 *     FIFO_POP_E(foo, element);
 *     ... Use element ...
 * }
 * else
 * {
 *     ... Don't use element ...
 * }
 * @endcode
 *
 * Accessing the FIFO is thread-safe without locking as long as there is a single writer and a single reader. To
 * support multiple writers or readers, multiple FIFOs have to be instantiated.
 *
 * Note that due to the implementation, it is not possible to completely fill the FIFO. In a FIFO with size 5,
 * pushing an additional element will fail when the FIFO already contains 4 elements. This happens because with
 * a simple read and write pointer there is no way to distinguish between a full and an empty FIFO.
 */


/* ---------------------------------------------------------------------------- */
/* Type definitions                                                             */
/* ---------------------------------------------------------------------------- */
typedef struct
{
    unsigned int readIdx;
    unsigned int writeIdx;
} hadm_fifo_metadata_t;

/* ---------------------------------------------------------------------------- */
/* Functions                                                                    */
/* ---------------------------------------------------------------------------- */
#define FIFO_UTILS_DIM(a) (sizeof(a) / sizeof((a)[0]))
#define WRITE(a, d) *((volatile unsigned int *)(a)) = (d)
#define READ(a) (*((volatile unsigned int *)(a)))

/**
 * @brief Initialize @a fifo.
 *
 * This function must be called before any other FIFO function.
 */
static inline void FIFO_Init(hadm_fifo_metadata_t *fifo)
{
    fifo->readIdx = 0;
    fifo->writeIdx = 0;
}

/**
 * @brief Increment a FIFO counter.
 */
static inline unsigned int FIFO_IncrementIdx(unsigned int idx, unsigned int fifoSize)
{
    idx++;
    if (idx == fifoSize)
    {
        idx = 0;
    }
    return idx;
}

static inline bool FIFO_IsFull(hadm_fifo_metadata_t fifo, unsigned int fifoSize)
{
    /* Since writeIdx is only updated by this thread, there is no need to access it volatile. Since readIdx is
     * updated by a different thread, it must be accessed volatile. No barriers are needed since we have a control
     * dependency between this access and subsequent writes to fifoElements. */
    return FIFO_IncrementIdx(fifo.writeIdx, fifoSize) == READ(&fifo.readIdx);
}

static inline bool FIFO_IsEmpty(hadm_fifo_metadata_t fifo)
{
    /* Since readIdx is only updated by this thread, there is no need to access it volatile. Since writeIdx is
     * updated by a different thread, it must be accessed volatile. No barriers are needed since we have a control
     * dependency between this access and subsequent reads from fifoElements. */
    return READ(&fifo.writeIdx) == fifo.readIdx;
}

/**
 * @brief Check if a FIFO is full.
 *
 * For thread-safe operation, this function shall only be called by the thread writing to the FIFO.
 *
 * @param[in,out] fifo lvalue expression of type ::hadm_fifo_metadata_t. This expression is evaluated exactly once.
 */
#define FIFO_IS_FULL(fifo) FIFO_IsFull(fifo, FIFO_UTILS_DIM(fifo##Elements))

/**
 * @brief Check if a FIFO is empty.
 *
 * For thread-safe operation, this function shall only be called by the thread reading from the FIFO.
 *
 * @param[in,out] fifo lvalue expression of type ::hadm_fifo_metadata_t. This expression is evaluated exactly once.
 */
#define FIFO_IS_EMPTY(fifo) FIFO_IsEmpty(fifo)


/**
 * @brief Push @a element in FIFO @a fifo (dynamic size).
 *
 * Before calling this function, the caller shall ensure that the FIFO is not full.
 *
 * @param[in,out] fifo lvalue expression of type ::hadm_fifo_metadata_t. This expression is evaluated multiple times so
 * must be free of side effects.
 * @param[out] fifoElements pointer to the FIFO buffer. @element is written somewhere in this array. This expression
 * is evaluated exactly once.
 * @param[in] fifoSize size of the FIFO buffer. This expression is evaluated exactly once.
 * @param[in] element rvalue expression. Written into @a fifoElements. This expression is evaluated exactly once.
 */
/* Since writeIdx is only updated by this thread, there is no need to access it volatile. However, when we update it,
 * we must make sure that it is really written to memory since it will be read by a different thread. Also, the new
 * value must appear after the fifoElements have been updated, so a barrier is needed. */
#define FIFO_PUSH(fifo, element)                                                                     \
    do                                                                                               \
    {                                                                                                \
        (fifo##Elements)[(fifo).writeIdx] = (element);                                               \
        __DMB();                                                                                     \
        WRITE(&(fifo).writeIdx, FIFO_IncrementIdx((fifo).writeIdx, FIFO_UTILS_DIM(fifo##Elements))); \
    } while (1U == 0U)

/**
 * @brief Pop and return an element from FIFO @a fifo (dynamic size).
 *
 * Before calling this function, the caller shall ensure that the FIFO is not empty.
 *
 * @param[in,out] fifo lvalue expression of type ::hadm_fifo_metadata_t. This expression is evaluated multiple times so
 * must be free of side effects.
 * @param[in] fifoElements pointer to the FIFO buffer. A single element is read from this array. This expression
 * is evaluated exactly once.
 * @param[in] fifoSize size of the FIFO buffer. This expression is evaluated exactly once.
 * @param[out] element lvalue expression. The popped element is written to this variable. This expression is evaluated
 * exactly once.
 */
/* Since readIdx is only updated by this thread, there is no need to access it volatile. However, when we update it,
 * we must make sure that it is really written to memory since it will be read by a different thread. Also, the new
 * value must appear after we have read the element (otherwise the other thread may overwrite the element), so a
 * barrier is needed. */
#define FIFO_POP(fifo, element)                    \
    do                                                                       \
    {                                                                        \
        (element) = (fifo##Elements)[(fifo).readIdx];                          \
        __DMB();                                                             \
        WRITE(&(fifo).readIdx, FIFO_IncrementIdx((fifo).readIdx, FIFO_UTILS_DIM(fifo##Elements))); \
    } while (1U == 0U)

#endif /* defined(gHadmAttackDetectionEnable_d) && (gHadmAttackDetectionEnable_d > 0) */

#endif /* __HADM_ATTACK_DETECTION_H__ */
