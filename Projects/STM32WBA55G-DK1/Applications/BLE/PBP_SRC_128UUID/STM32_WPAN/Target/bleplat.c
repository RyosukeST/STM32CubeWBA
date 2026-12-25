/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    bleplat.c
  * @author  MCD Application Team
  * @brief   This file implements the platform functions for BLE stack library.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#include "app_common.h"
#include "bleplat.h"
#include "app_ble.h"
#include "baes.h"
#include "pka_ctrl.h"
#include "ble_timer.h"
#include "blestack.h"
#include "host_stack_if.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(USE_128bit_UUID)
typedef struct
{
  uint16_t uuid16;
  uint8_t uuid128[16];
} BLEPLAT_AdvertisingUuidMap_t;

static uint8_t adv_data_rewritten[UINT8_MAX];
static uint8_t periodic_data_rewritten[UINT8_MAX];

/* UUID bytes are stored in the little-endian order used by BLE AD data. */
static const BLEPLAT_AdvertisingUuidMap_t adv_service_uuid_map[] =
{
  { 0x1852U, { 0x52U, 0x18U, 0x61U, 0x8DU, 0x03U, 0x5BU, 0xC2U, 0xB5U,
                0xC4U, 0x8AU, 0xD5U, 0xA1U, 0x49U, 0x05U, 0x34U, 0x0AU } },
  { 0x1856U, { 0x56U, 0x18U, 0x61U, 0x8DU, 0x03U, 0x5BU, 0xC2U, 0xB5U,
                0xC4U, 0x8AU, 0xD5U, 0xA1U, 0x49U, 0x05U, 0x34U, 0x0AU } }
};

static const BLEPLAT_AdvertisingUuidMap_t periodic_service_uuid_map[] =
{
  { 0x1851U, { 0x51U, 0x18U, 0x61U, 0x8DU, 0x03U, 0x5BU, 0xC2U, 0xB5U,
                0xC4U, 0x8AU, 0xD5U, 0xA1U, 0x49U, 0x05U, 0x34U, 0x0AU } }
};

static tBleStatus BLEPLAT_RewritePbpAdvData( const uint8_t* input,
                                              uint8_t input_length,
                                              uint8_t* output,
                                              size_t output_capacity,
                                              uint8_t* output_length,
                                              const BLEPLAT_AdvertisingUuidMap_t* uuid_map,
                                              size_t uuid_map_length )
{
  size_t input_offset = 0U;
  size_t output_offset = 0U;
  const size_t ad_length_field_size = sizeof(uint8_t);
  const size_t ad_type_field_size = sizeof(uint8_t);
  const size_t uuid16_size = sizeof(uint16_t);
  const size_t uuid128_size = sizeof(uuid_map[0].uuid128);
  const size_t service_data_length_prefix = ad_type_field_size + uuid16_size;
  const size_t service_data_uuid_offset = ad_length_field_size +
                                          ad_type_field_size;
  const size_t service_data_payload_offset = service_data_uuid_offset +
                                             uuid16_size;
  size_t i;

  if( ( output == NULL ) ||
      ( output_length == NULL ) ||
      ( ( input_length != 0U ) && ( input == NULL ) ) )
  {
    return BLE_STATUS_INVALID_PARAMS;
  }

  while( input_offset < (size_t)input_length )
  {
    size_t ad_length = input[input_offset];
    size_t ad_total_length;
    const BLEPLAT_AdvertisingUuidMap_t* matched_uuid = NULL;

    if( ad_length == 0U )
    {
      size_t padding_length = (size_t)input_length - input_offset;

      for( i = input_offset; i < (size_t)input_length; i++ )
      {
        if( input[i] != 0U )
        {
          return BLE_STATUS_INVALID_PARAMS;
        }
      }

      if( ( output_offset > output_capacity ) ||
          ( padding_length > ( output_capacity - output_offset ) ) ||
          ( padding_length > ( (size_t)UINT8_MAX - output_offset ) ) )
      {
        return BLE_STATUS_INVALID_PARAMS;
      }

      memcpy( &output[output_offset], &input[input_offset], padding_length );
      output_offset += padding_length;
      break;
    }

    if( ad_length > ( (size_t)input_length - input_offset -
                      ad_length_field_size ) )
    {
      return BLE_STATUS_INVALID_PARAMS;
    }

    ad_total_length = ad_length_field_size + ad_length;
    if( input[input_offset + ad_length_field_size] == 0x16U )
    {
      uint16_t service_uuid;

      if( ad_length < service_data_length_prefix )
      {
        return BLE_STATUS_INVALID_PARAMS;
      }

      service_uuid = (uint16_t)input[input_offset + service_data_uuid_offset] |
                     ( (uint16_t)input[input_offset + service_data_uuid_offset +
                                       sizeof(uint8_t)] << 8 );
      for( i = 0U; i < uuid_map_length; i++ )
      {
        if( uuid_map[i].uuid16 == service_uuid )
        {
          matched_uuid = &uuid_map[i];
          break;
        }
      }

      if( matched_uuid != NULL )
      {
        size_t rewritten_ad_length = ad_length + uuid128_size - uuid16_size;
        size_t payload_length = ad_length - service_data_length_prefix;
        size_t rewritten_total_length = ad_length_field_size +
                                        rewritten_ad_length;
        size_t output_uuid_offset = ad_length_field_size + ad_type_field_size;
        size_t output_payload_offset = output_uuid_offset + uuid128_size;

        if( ( rewritten_ad_length > (size_t)UINT8_MAX ) ||
            ( output_offset > output_capacity ) ||
            ( rewritten_total_length > ( output_capacity - output_offset ) ) ||
            ( rewritten_total_length > ( (size_t)UINT8_MAX - output_offset ) ) )
        {
          return BLE_STATUS_INVALID_PARAMS;
        }

        output[output_offset] = (uint8_t)rewritten_ad_length;
        output[output_offset + ad_length_field_size] = 0x21U;
        memcpy( &output[output_offset + output_uuid_offset],
                matched_uuid->uuid128, uuid128_size );
        memcpy( &output[output_offset + output_payload_offset],
                &input[input_offset + service_data_payload_offset],
                payload_length );
        output_offset += rewritten_total_length;
      }
      else
      {
        if( ( output_offset > output_capacity ) ||
            ( ad_total_length > ( output_capacity - output_offset ) ) ||
            ( ad_total_length > ( (size_t)UINT8_MAX - output_offset ) ) )
        {
          return BLE_STATUS_INVALID_PARAMS;
        }

        memcpy( &output[output_offset], &input[input_offset], ad_total_length );
        output_offset += ad_total_length;
      }
    }
    else
    {
      if( ( output_offset > output_capacity ) ||
          ( ad_total_length > ( output_capacity - output_offset ) ) ||
          ( ad_total_length > ( (size_t)UINT8_MAX - output_offset ) ) )
      {
        return BLE_STATUS_INVALID_PARAMS;
      }

      memcpy( &output[output_offset], &input[input_offset], ad_total_length );
      output_offset += ad_total_length;
    }

    input_offset += ad_total_length;
  }

  if( output_offset > (size_t)UINT8_MAX )
  {
    return BLE_STATUS_INVALID_PARAMS;
  }

  *output_length = (uint8_t)output_offset;
  return BLE_STATUS_SUCCESS;
}

#define BLE_WRAP_ACI_GAP_ADV_SET_ADV_DATA_PREPROC() \
  do { \
    uint8_t rewritten_length; \
    tBleStatus rewrite_status; \
    BLE_WRAP_PREPROC(); \
    if( Operation != HCI_SET_ADV_DATA_OPERATION_COMPLETE ) \
    { \
      return BLE_STATUS_INVALID_PARAMS; \
    } \
    rewrite_status = BLEPLAT_RewritePbpAdvData( Advertising_Data, \
                                                 Advertising_Data_Length, \
                                                 adv_data_rewritten, \
                                                 sizeof(adv_data_rewritten), \
                                                 &rewritten_length, \
                                                 adv_service_uuid_map, \
                                                 sizeof(adv_service_uuid_map) / \
                                                 sizeof(adv_service_uuid_map[0]) ); \
    if( rewrite_status != BLE_STATUS_SUCCESS ) \
    { \
      return rewrite_status; \
    } \
    Advertising_Data = adv_data_rewritten; \
    Advertising_Data_Length = rewritten_length; \
  } while(0)

#define BLE_WRAP_HCI_LE_SET_PERIODIC_ADVERTISING_DATA_PREPROC() \
  do { \
    uint8_t rewritten_length; \
    tBleStatus rewrite_status; \
    BLE_WRAP_PREPROC(); \
    if( Operation != HCI_SET_ADV_DATA_OPERATION_COMPLETE ) \
    { \
      return BLE_STATUS_INVALID_PARAMS; \
    } \
    rewrite_status = BLEPLAT_RewritePbpAdvData( Advertising_Data, \
                                                 Advertising_Data_Length, \
                                                 periodic_data_rewritten, \
                                                 sizeof(periodic_data_rewritten), \
                                                 &rewritten_length, \
                                                 periodic_service_uuid_map, \
                                                 sizeof(periodic_service_uuid_map) / \
                                                 sizeof(periodic_service_uuid_map[0]) ); \
    if( rewrite_status != BLE_STATUS_SUCCESS ) \
    { \
      return rewrite_status; \
    } \
    Advertising_Data = periodic_data_rewritten; \
    Advertising_Data_Length = rewritten_length; \
  } while(0)
#endif
#include "ble_wrap.c"

/*****************************************************************************/

void BLEPLAT_Init( void )
{

  return;
}

/*****************************************************************************/

void BLEPLAT_NvmStore( const uint64_t* ptr,
                              uint16_t size )
{
  UNUSED(ptr);
  UNUSED(size);

  APP_BLE_HostNvmStore();
  return;
}

/*****************************************************************************/

void BLEPLAT_RngGet( uint8_t n,
                     uint32_t* val )
{
  /* Read 32-bit random values from HW driver */
  HW_RNG_Get( n, val );
}

/*****************************************************************************/

void BLEPLAT_AesEcbEncrypt( const uint8_t* key,
                            const uint8_t* input,
                            uint8_t* output )
{
  BAES_EcbCrypt( key, input, output, 1 );
}

/*****************************************************************************/

void BLEPLAT_AesCmacSetKey( const uint8_t* key )
{
  BAES_CmacSetKey( key );
}

/*****************************************************************************/

void BLEPLAT_AesCmacCompute( const uint8_t* input,
                             uint32_t input_length,
                             uint8_t* output_tag )
{
  BAES_CmacCompute( input, input_length, output_tag );
}

/*****************************************************************************/

int BLEPLAT_AesCcmCrypt( uint8_t mode,
                         const uint8_t* key,
                         uint8_t iv_length,
                         const uint8_t* iv,
                         uint16_t add_length,
                         const uint8_t* add,
                         uint32_t input_length,
                         const uint8_t* input,
                         uint8_t tag_length,
                         uint8_t* tag,
                         uint8_t* output )
{
  return BAES_CcmCrypt( mode, key, iv_length, iv, add_length, add,
                        input_length, input, tag_length, tag, output );
}

/*****************************************************************************/

int BLEPLAT_PkaStartP256Key( const uint32_t* local_private_key )
{
  return PKACTRL_StartP256Key( local_private_key );
}

/*****************************************************************************/

void BLEPLAT_PkaReadP256Key( uint32_t* local_public_key )
{
  PKACTRL_ReadP256Key( local_public_key );
}

/*****************************************************************************/

int BLEPLAT_PkaStartDhKey( const uint32_t* local_private_key,
                           const uint32_t* remote_public_key )
{
  return PKACTRL_StartDhKey( local_private_key, remote_public_key );
}

/*****************************************************************************/

int BLEPLAT_PkaReadDhKey( uint32_t* dh_key )
{
  return PKACTRL_ReadDhKey( dh_key );
}

/*****************************************************************************/

void PKACTRL_CB_Complete( void )
{
  BLEPLATCB_PkaComplete( );

  BleStackCB_Process( );
}

/*****************************************************************************/

uint8_t BLEPLAT_TimerStart( uint16_t id,
                            uint32_t timeout )
{
  return BLE_TIMER_Start( id, timeout );
}

/*****************************************************************************/

void BLEPLAT_TimerStop( uint16_t id )
{
  BLE_TIMER_Stop( id );
}
/*****************************************************************************/
