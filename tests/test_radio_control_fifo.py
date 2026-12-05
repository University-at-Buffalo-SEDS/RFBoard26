"""Compile the actual RF owned-TX queue under sanitizers; no hardware outputs."""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest
ROOT = Path(__file__).resolve().parents[1]

class RadioControlFifoTests(unittest.TestCase):
    def _run_case(self, test, *, real_air=False, lora=False, lookahead=2056, turn=False):
        source = (ROOT/'Core/Src/radio.c').read_text()
        types = '\n'.join(re.search(r'typedef struct \{[^}]*\} '+name+';', source).group()
                          for name in ['radio_tx_item_t', 'radio_tx_queue_item_t'])
        read = source[source.index('static uint8_t radio_read_uleb128('):source.index('static uint32_t radio_uart_flow_id_from_payload(')]
        remove = source[source.index('static void radio_uart_remove_queue_index('):source.index('static void radio_uart_drop_stale_locked(')]
        start = source.index('static uint8_t radio_uart_independent_control(', source.index('static HAL_StatusTypeDef radio_uart_enqueue_sedsnet_parts('))
        independent = source[start:source.index('/* Put an item removed for transmission', start)]
        split = independent.index('#if !RFBOARD_LORA_SCHEDULER')
        dequeue = independent[split:]
        independent = independent[:split]
        from test_radio_funded_packet_boundary import function
        crc = function((ROOT/'tests/radio_crc_reference.h').read_text(), 'uint32_t launchcore_crc32(')
        ack = function(source, 'static uint8_t radio_uart_ack_contract(') + function(source, 'static uint8_t radio_uart_ack_contracts(')
        start = source.index('static HAL_StatusTypeDef radio_uart_enqueue_sedsnet_parts(')
        enqueue = source[start:source.index('/* Only canonical packets', start)]
        stale_start = source.index('static void radio_uart_drop_stale_locked(')
        stale = source[stale_start:source.index('static HAL_StatusTypeDef radio_uart_enqueue_frame(', stale_start)]
        count_start = source.index('uint32_t radio_uart_tx_queue_count(void)')
        count = source[count_start:source.index('radio_uart_stats_t radio_uart_stats_snapshot', count_start)]
        retry_start = source.index('static HAL_StatusTypeDef __attribute__((unused))\nradio_uart_requeue_frame_front(')
        retry = source[retry_start:source.index('static uint32_t radio_uart_tx_timeout_ms(', retry_start)]
        preamble = r'''
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <assert.h>
typedef unsigned HAL_StatusTypeDef;
#define HAL_OK 0U
#define HAL_ERROR 1U
#define HAL_BUSY 2U
#define RADIO_UART_FRAME_HEADER_SIZE 4U
#define RADIO_UART_FRAME_BUF_SIZE 1028U
#define RADIO_UART_TX_QUEUE_SLOTS 12U
#define RADIO_UART_TX_QUEUE_BYTE_CAPACITY 2056U
#define RADIO_UART_TX_CONTROL_RESERVE_BYTES 256U
#define RADIO_UART_TX_CONTROL_RESERVE_SLOTS 2U
#define RADIO_UART_FRAME_SYNC_0 0xa5
#define RADIO_UART_FRAME_SYNC_1 0x5a
#define RADIO_UART_PRIORITY_NETWORK_CONTROL 254U
#define RADIO_UART_SCHED_FALLBACK_FLOW 0U
#define RADIO_UART_CLASS_NETWORK_CONTROL 2U
#define RADIO_UART_CLASS_APPLICATION 0U
#define RADIO_UART_TX_MAX_AGE_MS 1500U
'''
        globals_ = r'''
static radio_tx_queue_item_t g_tx_queue[RADIO_UART_TX_QUEUE_SLOTS];
static radio_tx_item_t g_tx_dma_item __attribute__((unused));
static uint32_t g_tx_dma_busy __attribute__((unused));
static uint8_t g_tx_queue_bytes[RADIO_UART_TX_QUEUE_BYTE_CAPACITY];
static uint32_t g_tx_count, g_tx_queue_bytes_used, g_tx_busy, g_tx_enqueued, g_tx_last_flow_id, g_tx_budget_misses, g_radio_tx_ok __attribute__((unused));
static uint32_t g_tx_queue_high_water, g_tx_dma_ack_offset_ms __attribute__((unused));
static uint8_t g_tx_dma_ack_frames __attribute__((unused));
#if !RFBOARD_LORA_SCHEDULER
static uint8_t g_tx_independent_streak, g_tx_ack_only_admission;
#define completed(item) radio_uart_account_completed_item(item)
#else
#define completed(item) ((void)0)
#endif
static unsigned radio_uart_lock_tx_queue(void){return HAL_OK;}
static void radio_uart_unlock_tx_queue(void){}
static uint32_t clock_ms=1, g_tx_drops, g_tx_drop_stale;
static uint32_t radio_now_ms(void){return clock_ms;}
/* GPS thinning (radio_gps_thin) sees no type here: scheduler cases are never thinned. */
#define SEDS_DT_GPS_DATA 100U
#define SEDS_DT_GPS_NAV 238278026U
static uint32_t radio_uart_flow_id_from_payload(const uint8_t *p, size_t n, uint64_t *t){(void)p;(void)n;(void)t;return 0U;}
static uint32_t radio_uart_queue_index_at_offset(uint32_t offset){return offset;}
static uint32_t radio_uart_air_ms(uint16_t n){return n;}
'''
        if real_air:
            air_start = source.index('static uint32_t radio_uart_air_ms(uint16_t len)\n{')
            air = source[air_start:source.index('\n#if !RFBOARD_LORA_SCHEDULER', air_start)]
            globals_ = globals_.replace('static uint32_t radio_uart_air_ms(uint16_t n){return n;}', '')
        else:
            air = ''
        account = function(source, 'static void radio_uart_account_completed_item(').replace('static void radio_uart_account_completed_item(', 'static void __attribute__((unused)) radio_uart_account_completed_item(') if not lora else ''
        tail_support = source[source.index('/* One receipt group, anchored'):source.index('enum {\n  RADIO_PACKET_ACTIVE')]
        tail_support += '\nstatic uint64_t g_tx_closed_ack_ids[4];\nstatic uint8_t g_tx_closed_ack_count;\n'
        ack = tail_support + function(source, 'static uint8_t radio_uart_ack_ids_are_new(') + ack
        if lora: crc = ack = ''
        preamble += '\n#define RFBOARD_LORA_SCHEDULER ' + str(int(lora)) + '\n'
        preamble += '#define RADIO_UART_TX_NORMAL_LOOKAHEAD_BYTES ' + str(lookahead) + 'U\n'
        preamble += '#define RADIO_AIR_BIT_RATE_BPS 64000U\n#define RADIO_AIR_SHARE_PERCENT 40U\n#define RADIO_AIR_FRAME_OVERHEAD_BYTES 16U\n'
        if turn:
            # Air turns: the turn helpers live outside the extracted queue code.
            preamble += '#define RADIO_TURN_PERIOD_MS 200U\n'
            globals_ += 'static uint32_t g_turn_left=691U;\nstatic uint32_t __attribute__((unused)) radio_uart_turn_bytes_left(uint32_t now){(void)now;return g_turn_left;}\n'
        with tempfile.TemporaryDirectory() as tmp:
            exe=str(Path(tmp)/'queue-test')
            subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-fsanitize=address,undefined','-x','c','-','-o',exe],
                           input=preamble+types+globals_+air+read+remove+stale+count+independent+crc+ack+account+'\n'+dequeue+enqueue+retry+test,text=True,check=True)
            subprocess.run([exe],check=True)

    def test_pending_independent_retry_retains_one_owner_through_dma(self):
        from test_radio_funded_packet_boundary import ACK_FIXTURES
        frames = '\n'.join(re.search(r'static const uint8_t ' + name + r'\[\]=\{[^;]+;', ACK_FIXTURES).group() for name in ['und', 'fc'])
        self._run_case(frames + r'''int main(void){
 radio_uart_drop_stale_locked(0);
 radio_tx_item_t out;
 assert(radio_uart_enqueue_sedsnet_parts(und,sizeof(und),NULL,0U,255)==HAL_OK);
 for(unsigned i=0;i<18;i++)
   assert(radio_uart_enqueue_sedsnet_parts(und,sizeof(und),NULL,0U,255)==HAL_BUSY);
 assert(g_tx_count==1 && g_tx_queue_bytes_used==sizeof(und));
 assert(radio_uart_enqueue_sedsnet_parts(fc,sizeof(fc),NULL,0U,255)==HAL_OK);
 assert(radio_uart_dequeue_frame_with_budget(&out,sizeof(und)));
 assert(out.len==sizeof(und) && memcmp(out.data,und,sizeof(und))==0);
 g_tx_dma_item=out;g_tx_dma_busy=1;
 assert(radio_uart_enqueue_sedsnet_parts(und,sizeof(und),NULL,0U,255)==HAL_BUSY);
 assert(g_tx_count==1 && g_tx_queue_bytes_used==sizeof(fc));
 g_tx_dma_busy=0;
 assert(radio_uart_enqueue_sedsnet_parts(und,sizeof(und),NULL,0U,255)==HAL_OK);
 assert(radio_uart_dequeue_frame_with_budget(&out,sizeof(und)));
 assert(out.len==sizeof(fc) && memcmp(out.data,fc,sizeof(fc))==0);
 assert(radio_uart_dequeue_frame_with_budget(&out,sizeof(und)));
 assert(out.len==sizeof(und) && memcmp(out.data,und,sizeof(und))==0);
 uint8_t schema[16]={165,90,12,0,0x61,0,0,3};
 assert(radio_uart_enqueue_sedsnet_parts(schema,sizeof(schema),NULL,0U,254)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(schema,sizeof(schema),NULL,0U,254)==HAL_OK);
 assert(g_tx_count==2 && g_tx_queue_bytes_used==2*sizeof(schema));
 }''')

    def test_short_ordinary_lookahead_counts_dma_and_preserves_control_credit(self):
        from test_radio_funded_packet_boundary import ACK_FIXTURES
        frames = '\n'.join(re.search(r'static const uint8_t ' + name + r'\[\]=\{[^;]+;', ACK_FIXTURES).group() for name in ['und', 'fc'])
        self._run_case(frames + r'''int main(void){
 radio_uart_drop_stale_locked(0);
 uint8_t schema[196]={165,90,192,0,0x61,0,0,3};
 uint8_t next[16]={165,90,12,0,0x61,0,0,3};
 radio_tx_item_t out;
 assert(radio_uart_enqueue_sedsnet_parts(schema,sizeof(schema),NULL,0U,254)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(next,sizeof(next),NULL,0U,254)==HAL_BUSY);
 assert(radio_uart_enqueue_sedsnet_parts(und,sizeof(und),NULL,0U,255)==HAL_OK);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(out.len==sizeof(und));
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(out.len==sizeof(schema));g_tx_dma_item=out;g_tx_dma_busy=1;
 assert(radio_uart_enqueue_sedsnet_parts(next,sizeof(next),NULL,0U,254)==HAL_BUSY);
 assert(radio_uart_enqueue_sedsnet_parts(fc,sizeof(fc),NULL,0U,255)==HAL_OK);
 g_tx_dma_busy=0;
 assert(radio_uart_enqueue_sedsnet_parts(next,sizeof(next),NULL,0U,254)==HAL_OK);
 assert(g_tx_count==2 && g_tx_drops==0);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 uint8_t large[520]={165,90,4,2,0x61,0,0,3};
 assert(radio_uart_enqueue_sedsnet_parts(large,sizeof(large),NULL,0U,254)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(next,sizeof(next),NULL,0U,254)==HAL_BUSY);
 assert(g_tx_count==1 && g_tx_queue_bytes_used==sizeof(large));
 }''', lookahead=196)

    def test_ack_only_loan_leaves_fifo_and_invalid_owners_unchanged(self):
        from test_radio_funded_packet_boundary import ACK_FIXTURES
        frames = '\n'.join(re.search(r'static const uint8_t ' + name + r'\[\]=\{[^;]+;', ACK_FIXTURES).group() for name in ['und', 'fc'])
        self._run_case(frames + r'''int main(void){
 radio_uart_drop_stale_locked(0);
 uint8_t schema[16]={165,90,12,0,0x61,0,0,3};radio_tx_item_t out;
 assert(radio_uart_enqueue_sedsnet_parts(schema,sizeof(schema),NULL,0U,254)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(und,sizeof(und),NULL,0U,255)==HAL_OK);
 unsigned count=g_tx_count,bytes=g_tx_queue_bytes_used;
 g_tx_ack_only_admission=1;g_tx_independent_streak=7;
 assert(!radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(g_tx_count==count&&g_tx_queue_bytes_used==bytes);
 g_tx_independent_streak=0;
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(out.len==sizeof(und)&&memcmp(out.data,und,sizeof(und))==0);
 assert(g_tx_count==1&&memcmp(g_tx_queue_bytes,schema,sizeof(schema))==0);
 assert(!radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(g_tx_count==1&&g_tx_queue_bytes_used==sizeof(schema));
 uint8_t bad[sizeof(fc)];memcpy(bad,fc,sizeof(bad));bad[sizeof(bad)-1]^=1;
 assert(radio_uart_enqueue_sedsnet_parts(bad,sizeof(bad),NULL,0U,255)==HAL_OK);
 count=g_tx_count;bytes=g_tx_queue_bytes_used;
 assert(!radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(g_tx_count==count&&g_tx_queue_bytes_used==bytes);
 g_tx_ack_only_admission=0;
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(out.len==sizeof(bad)&&memcmp(out.data,bad,sizeof(bad))==0);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(out.len==sizeof(schema)&&memcmp(out.data,schema,sizeof(schema))==0);
 return 0;
}''')

    def test_ack_bypasses_schema_without_losing_template_order_or_bounding(self):
        test = r'''
static void frame(uint8_t *p,unsigned n,unsigned marker,int sdt) {
 memset(p,0,n);p[0]=0xa5;p[1]=0x5a;p[2]=(n-4)&255;p[3]=(n-4)>>8;
 if(sdt){p[4]=0x61;p[5]=0;p[6]=0;p[7]=marker;}
 else {p[4]=0x0a;p[5]=1;p[6]=1;p[7]=marker;}
}
static void reset(void){g_tx_count=0;g_tx_queue_bytes_used=0;g_radio_tx_ok=0;g_tx_independent_streak=0;}
int main(void) {
 uint8_t schema[1028],ack[20],small[16];radio_tx_item_t out;
 frame(schema,sizeof(schema),10,1);frame(ack,sizeof(ack),0,0);
 assert(!radio_uart_independent_control(schema,sizeof(schema),255));
 assert(radio_uart_independent_control(ack,sizeof(ack),255));
 assert(!radio_uart_independent_control(ack,sizeof(ack),16));
 assert(radio_uart_enqueue_sedsnet_parts(schema,sizeof(schema),NULL,0U,254)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(schema,sizeof(schema),NULL,0U,254)==HAL_BUSY);
 for(unsigned i=1;i<=3;i++){ack[7]=i;assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,255)==HAL_OK);}
 assert(g_tx_count==4);
 for(unsigned i=1;i<=3;i++){
  assert(radio_uart_dequeue_frame_with_budget(&out,2000));assert(out.data[7]==i);
  completed(&out);g_radio_tx_ok++;
 }
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.data[7]==10);
 assert(!g_tx_count&&!g_tx_queue_bytes_used);
 reset();
 for(unsigned i=0;i<2;i++){frame(small,sizeof(small),10+i,1);assert(radio_uart_enqueue_sedsnet_parts(small,sizeof(small),NULL,0U,254)==HAL_OK);}
 assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,255)==HAL_OK);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.data[7]==3);completed(&out);g_radio_tx_ok++;
 for(unsigned i=0;i<2;i++){assert(radio_uart_dequeue_frame_with_budget(&out,2000));assert(out.data[7]==10+i);completed(&out);g_radio_tx_ok++;}
 reset();frame(small,sizeof(small),0,1);
 for(unsigned i=0;i<10;i++)assert(radio_uart_enqueue_sedsnet_parts(small,sizeof(small),NULL,0U,254)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(small,sizeof(small),NULL,0U,254)==HAL_BUSY);
 for(unsigned i=0;i<2;i++)assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,255)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,255)==HAL_BUSY);
 g_radio_tx_ok=7;g_tx_independent_streak=7;
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.data[4]==0x61);
 g_radio_tx_ok=8;g_tx_independent_streak=0;
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.data[6]==1);
 assert(g_tx_count==10);
 reset();
 frame(small,sizeof(small),60,1);
 assert(radio_uart_enqueue_sedsnet_parts(small,sizeof(small),NULL,0U,254)==HAL_OK);
 frame(ack,sizeof(ack),61,0);
 assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,253)==HAL_OK);
 frame(ack,sizeof(ack),62,0);
 assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,255)==HAL_OK);
 frame(ack,sizeof(ack),63,0);
 assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,255)==HAL_OK);
 /* An ACK must outrank older independent routine traffic; equal priorities
  * retain FIFO order and the encoded SDT history stays intact. */
 for(unsigned marker=62;marker<=63;marker++){
  assert(radio_uart_dequeue_frame_with_budget(&out,2000));
  assert(out.data[7]==marker);completed(&out);g_radio_tx_ok++;
 }
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.data[7]==61);completed(&out);g_radio_tx_ok++;
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.data[7]==60);completed(&out);g_radio_tx_ok++;
 assert(!g_tx_count&&!g_tx_queue_bytes_used);
 /* Routine canonical heartbeats can bypass encoded history at dequeue, but
  * must not consume the two slots reserved for commands and ACKs. */
 reset(); frame(small,sizeof(small),70,0); small[6]=100;
 assert(radio_uart_independent_control(small,sizeof(small),253));
 for(unsigned i=0;i<10;i++)assert(radio_uart_enqueue_sedsnet_parts(small,sizeof(small),NULL,0U,253)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(small,sizeof(small),NULL,0U,253)==HAL_BUSY);
 frame(schema,16,71,1);
 assert(radio_uart_enqueue_sedsnet_parts(schema,16,NULL,0U,255)==HAL_BUSY); /* SDT cannot claim reserve. */
 frame(ack,sizeof(ack),72,0);
 assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,255)==HAL_OK);
 frame(ack,sizeof(ack),73,0); ack[6]=110;
 assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,254)==HAL_OK);
 assert(g_tx_count==12 && g_tx_queue_bytes_used==10*sizeof(small)+2*sizeof(ack));
 assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,254)==HAL_BUSY);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.data[7]==72);completed(&out);g_radio_tx_ok++;
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.data[7]==73);completed(&out);g_radio_tx_ok++;
 assert(g_tx_count==10);
 /* Byte reservation is independent of slot reservation and has the same
  * classification. Accepted ordinary bytes and SDT order remain owned. */
 reset(); frame(schema,1000,74,1);
 assert(radio_uart_enqueue_sedsnet_parts(schema,1000,NULL,0U,253)==HAL_OK);
 frame(schema,750,75,0); schema[6]=100;
 assert(radio_uart_enqueue_sedsnet_parts(schema,750,NULL,0U,253)==HAL_OK);
 frame(schema,60,76,0); schema[6]=100;
 assert(radio_uart_enqueue_sedsnet_parts(schema,60,NULL,0U,253)==HAL_BUSY);
 frame(schema,60,77,1);
 assert(radio_uart_enqueue_sedsnet_parts(schema,60,NULL,0U,255)==HAL_BUSY);
 frame(ack,sizeof(ack),78,0);
 assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,255)==HAL_OK);
 frame(ack,sizeof(ack),79,0);ack[6]=110;
 assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,254)==HAL_OK);
 assert(g_tx_count==4 && g_tx_queue_bytes_used==1790);
 reset(); clock_ms=1;
 radio_uart_drop_stale_locked(0); /* Keep legacy helper covered, with an empty queue. */
 frame(small,sizeof(small),41,1);
 assert(radio_uart_enqueue_sedsnet_parts(small,sizeof(small),NULL,0U,16)==HAL_OK);
 frame(small,sizeof(small),42,1);
 assert(radio_uart_enqueue_sedsnet_parts(small,sizeof(small),NULL,0U,16)==HAL_OK);
 clock_ms=2000;
 assert(radio_uart_tx_queue_count()==2); /* Observation cannot discard accepted SDT. */
 assert(g_tx_drops==0 && g_tx_drop_stale==0);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(out.len==2*sizeof(small) && out.data[7]==41 && out.data[sizeof(small)+7]==42);
 completed(&out);g_radio_tx_ok++;
 assert(radio_uart_tx_queue_count()==0);
}
'''
        self._run_case(test)

    def test_ordinary_batch_preserves_bytes_budget_priority_and_retry(self):
        self._run_case(r'''
static void frame(uint8_t *p,unsigned n,unsigned marker,int sdt) {
 memset(p,0,n);p[0]=0xa5;p[1]=0x5a;p[2]=(n-4)&255;p[3]=(n-4)>>8;
 if(sdt){p[4]=0x61;p[5]=0;p[6]=0;p[7]=marker;}
 else {p[4]=0x0a;p[5]=1;p[6]=1;p[7]=marker;}
}
static void reset(void){g_tx_count=0;g_tx_queue_bytes_used=0;g_radio_tx_ok=0;g_tx_independent_streak=0;}
int main(void) {
 uint8_t a[40],b[60],c[120],ack[20],large[300];radio_tx_item_t out;
 radio_uart_drop_stale_locked(0);
 frame(a,sizeof(a),10,1);frame(b,sizeof(b),11,1);frame(c,sizeof(c),12,1);frame(ack,sizeof(ack),13,0);
 assert(radio_uart_enqueue_sedsnet_parts(a,sizeof(a),NULL,0U,16)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(b,sizeof(b),NULL,0U,16)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(c,sizeof(c),NULL,0U,16)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,255)==HAL_OK);
 /* An independent ACK keeps its own immediate DMA turn. */
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(ack));
 assert(!memcmp(out.data,ack,sizeof(ack)));completed(&out);g_radio_tx_ok++;
 /* Only already-owned adjacent ordinary frames fit within one196-byte burst. */
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(a)+sizeof(b));
 assert(!memcmp(out.data,a,sizeof(a))&&!memcmp(out.data+sizeof(a),b,sizeof(b)));
 assert(g_tx_count==1&&g_tx_queue_bytes_used==sizeof(c));
 /* A transient HAL failure requeues every byte as one owned item, ahead of c. */
 assert(radio_uart_requeue_frame_front(&out)==HAL_OK);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(a)+sizeof(b));
 assert(!memcmp(out.data,a,sizeof(a))&&!memcmp(out.data+sizeof(a),b,sizeof(b)));
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(c));
 assert(!memcmp(out.data,c,sizeof(c))&&!g_tx_count&&!g_tx_queue_bytes_used);
 reset();
 assert(radio_uart_enqueue_sedsnet_parts(a,sizeof(a),NULL,0U,16)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(b,sizeof(b),NULL,0U,16)==HAL_OK);
 /* The actual aggregate air cost must fit the caller's unchanged budget. */
 assert(radio_uart_dequeue_frame_with_budget(&out,90)&&out.len==sizeof(a));
 assert(radio_uart_dequeue_frame_with_budget(&out,90)&&out.len==sizeof(b));
 reset();
 assert(radio_uart_enqueue_sedsnet_parts(a,sizeof(a),NULL,0U,16)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(b,sizeof(b),NULL,0U,17)==HAL_OK);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(a));
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(b));
 reset();
 /* Dependent high-priority discovery and independent routine controls stay separate. */
 assert(radio_uart_enqueue_sedsnet_parts(a,sizeof(a),NULL,0U,254)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(b,sizeof(b),NULL,0U,254)==HAL_OK);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(a));
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(b));
 reset();frame(large,sizeof(large),20,1);
 assert(radio_uart_enqueue_sedsnet_parts(large,sizeof(large),NULL,0U,16)==HAL_OK);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(large));
 assert(!memcmp(out.data,large,sizeof(large))); /* Existing legal single-frame capacity unchanged. */
}
''')

    def test_batch_uses_real_air_budget_and_keeps_storage_sizes(self):
        self._run_case(r"""
_Static_assert(sizeof(radio_tx_item_t)==1044, "DMA storage unchanged");
_Static_assert(sizeof(radio_tx_queue_item_t)==16, "queue storage unchanged");
int main(void) {
 uint8_t a[40]={0},b[60]={0};radio_tx_item_t out;
 radio_uart_drop_stale_locked(0);
 assert(radio_uart_enqueue_sedsnet_parts(a,sizeof(a),NULL,0U,16)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(b,sizeof(b),NULL,0U,16)==HAL_OK);
 assert(radio_uart_air_ms(40)==18 && radio_uart_air_ms(60)==24);
 assert(radio_uart_air_ms(100)==37 && radio_uart_air_ms(196)==67);
 assert(radio_uart_dequeue_frame_with_budget(&out,31)&&out.len==40);
 assert(radio_uart_requeue_frame_front(&out)==HAL_OK);
 assert(radio_uart_dequeue_frame_with_budget(&out,37)&&out.len==100);
 assert(!g_tx_count && !g_tx_queue_bytes_used);
}
""", real_air=True)

    def test_lora_path_keeps_single_frame_service(self):
        self._run_case(r"""
int main(void) {
 uint8_t a[40]={0},b[60]={0};radio_tx_item_t out;
 radio_uart_drop_stale_locked(0);
 assert(radio_uart_enqueue_sedsnet_parts(a,sizeof(a),NULL,0U,16)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(b,sizeof(b),NULL,0U,16)==HAL_OK);
 assert(radio_uart_dequeue_frame_with_budget(&out,100)&&out.len==40);
 assert(radio_uart_dequeue_frame_with_budget(&out,100)&&out.len==60);
 assert(!g_tx_count && !g_tx_queue_bytes_used);
}
""", lora=True)

    def test_completed_owed_fifo_turn_reopens_priority_even_if_head_was_control(self):
        from test_radio_receipt_promotion_dedup import ACK_AND_NORMAL_FIXTURES
        fixtures='\n'.join(re.search(r'static const uint8_t '+name+r'\[\]=\{[^}]*\};',ACK_AND_NORMAL_FIXTURES).group() for name in ['d1','d7'])
        self._run_case(fixtures+r"""
int main(void) {
 uint8_t ordinary[40]={0};radio_tx_item_t out;
 radio_uart_drop_stale_locked(0);g_tx_independent_streak=7;
 assert(radio_uart_enqueue_sedsnet_parts(d1,sizeof(d1),NULL,0U,254)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(ordinary,sizeof(ordinary),NULL,0U,16)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(d7,sizeof(d7),NULL,0U,255)==HAL_OK);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(d1));
 completed(&out);assert(g_tx_independent_streak==0);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(d7));
 assert(!memcmp(out.data,d7,sizeof(d7)));completed(&out);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(ordinary));
 return 0;
}
""")

    def test_ordinary_tx_history_does_not_spend_the_control_fairness_quota(self):
        from test_radio_receipt_promotion_dedup import ACK_AND_NORMAL_FIXTURES
        fixture = re.search(r'static const uint8_t d1\[\]=\{[^}]*\};', ACK_AND_NORMAL_FIXTURES).group()
        self._run_case(fixture + r"""
int main(void) {
 uint8_t ordinary[40]={0};radio_tx_item_t out;
 radio_uart_drop_stale_locked(0);
 /* Seven completed ordinary frames cannot represent seven control turns. */
 g_radio_tx_ok=7;
 assert(radio_uart_enqueue_sedsnet_parts(ordinary,sizeof(ordinary),NULL,0U,16)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(d1,sizeof(d1),NULL,0U,255)==HAL_OK);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(out.len==sizeof(d1)&&!memcmp(out.data,d1,sizeof(d1)));
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(ordinary));
 return 0;
}
""")

    def test_receipts_share_one_burst_without_skipping_ordinary_turn(self):
        from test_radio_receipt_promotion_dedup import ACK_AND_NORMAL_FIXTURES
        fixtures='\n'.join(re.search(r'static const uint8_t '+name+r'\[\]=\{[^}]*\};', ACK_AND_NORMAL_FIXTURES).group() for name in ['d1','d7','d8'])
        self._run_case(fixtures+r"""
int main(void) {
 uint8_t ordinary[40]={0};radio_tx_item_t out;
 radio_uart_drop_stale_locked(0);
 assert(radio_uart_enqueue_sedsnet_parts(ordinary,sizeof(ordinary),NULL,0U,16)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(d1,sizeof(d1),NULL,0U,255)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(d7,sizeof(d7),NULL,0U,255)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(d8,sizeof(d8),NULL,0U,255)==HAL_OK);
 g_radio_tx_ok=5;g_tx_independent_streak=5;
 /* Only two control frames remain before the original owed FIFO turn. */
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(out.len==sizeof(d1)+sizeof(d7));
 assert(!memcmp(out.data,d1,sizeof(d1))&&!memcmp(out.data+sizeof(d1),d7,sizeof(d7)));
 assert(out.uart_frames==2);completed(&out);g_radio_tx_ok+=out.uart_frames;
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(ordinary));
 completed(&out);++g_radio_tx_ok;
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==sizeof(d8));
 assert(!memcmp(out.data,d8,sizeof(d8))&&!g_tx_count&&!g_tx_queue_bytes_used);
}
""")

    def test_requeued_batch_keeps_original_logical_slot_budget(self):
        self._run_case(r"""
int main(void) {
 uint8_t a[40]={0},b[60]={0},small[16]={0};radio_tx_item_t out;
 radio_uart_drop_stale_locked(0);
 assert(radio_uart_enqueue_sedsnet_parts(a,sizeof(a),NULL,0U,16)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(b,sizeof(b),NULL,0U,16)==HAL_OK);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000)&&out.len==100&&out.uart_frames==2);
 assert(radio_uart_requeue_frame_front(&out)==HAL_OK);
 for(unsigned i=0;i<8;++i)assert(radio_uart_enqueue_sedsnet_parts(small,sizeof(small),NULL,0U,16)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(small,sizeof(small),NULL,0U,16)==HAL_BUSY);
 assert(g_tx_count==9); /* Two owned UARTframes share one descriptor, not an extra admission slot. */
}
""")

    def test_turn_bundles_one_contiguous_run_with_acks_first_and_within_the_turn(self):
        """Air turns: RF must hand the modem one contiguous run per turn (a
        refill pause over S6 split bursts and the station's gap write met the
        late packets: RF GPS and board health were lost). About 512 B of
        ordinary frames are encoded ahead and go in one DMA write; an ACK still
        goes first, at the head of the next write, and no write runs past the
        turn's burst."""
        test = r'''
static void frame(uint8_t *p,unsigned n,unsigned marker){
 memset(p,0,n);p[0]=0xa5;p[1]=0x5a;p[2]=(n-4)&255;p[3]=(n-4)>>8;p[4]=0xca;p[5]=1;p[6]=1;p[7]=marker;
}
int main(void){
 radio_uart_drop_stale_locked(0);
 uint8_t tel[100],ack[20];radio_tx_item_t out;
 frame(tel,sizeof(tel),9);frame(ack,sizeof(ack),0);
 /* Five 100 B telemetry frames are owned ahead (not one 196 B lookahead). */
 for(unsigned i=0;i<5;i++) assert(radio_uart_enqueue_sedsnet_parts(tel,sizeof(tel),NULL,0U,16)==HAL_OK);
 /* An ACK queued behind them leaves first. */
 assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,255)==HAL_OK);
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(out.len==sizeof(ack));
 /* The telemetry goes as one contiguous DMA write. */
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(out.len==5*sizeof(tel));
 /* While a bundle drains, the next one is encoded (no refill pause), and an
  * ACK that arrives meanwhile heads the next write. */
 g_tx_dma_item=out;g_tx_dma_busy=1;
 for(unsigned i=0;i<3;i++) assert(radio_uart_enqueue_sedsnet_parts(tel,sizeof(tel),NULL,0U,16)==HAL_OK);
 assert(radio_uart_enqueue_sedsnet_parts(ack,sizeof(ack),NULL,0U,255)==HAL_OK);
 g_tx_dma_busy=0;
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(out.len==sizeof(ack));
 /* Near the end of the turn's burst a write carries only what still fits. */
 g_turn_left=250U;
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(out.len==2*sizeof(tel));
 g_turn_left=691U;
 assert(radio_uart_dequeue_frame_with_budget(&out,2000));
 assert(out.len==sizeof(tel));
 return 0;
}
'''
        self._run_case(test, lookahead=196, turn=True)

