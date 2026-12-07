"""Offline engines for the pinned Bionic binaries, independent of ROS."""
import ctypes as C
import json
import os
from pathlib import Path
import subprocess
import wave

PREFIX = Path(os.environ.get('PHASE8_AUDIO_PREFIX','/tmp/jethexa-phase8-audio/usr'))
MODEL = PREFIX/'share/pocketsphinx/model/en-us'


def synthesize(text, path, rate=155, volume=80, voice='en-us'):
    subprocess.run([str(PREFIX/'bin/espeak-ng'),'-v',voice,'-s',str(rate),'-a',str(volume),
                    '-w',str(path),'--stdin'],input=text.encode(),check=True,timeout=6)
    with wave.open(str(path),'rb') as audio:
        duration=audio.getnframes()/audio.getframerate()
    if duration<=0:
        raise ValueError('Empty synthesized waveform')
    return duration


class Decoder:
    """Persistent PocketSphinx using the legacy ABI shipped on Ubuntu 18.04."""
    def __init__(self):
        base=C.CDLL('libsphinxbase.so.3')
        ps=C.CDLL('libpocketsphinx.so.3')
        pointer=C.c_void_p
        def bind(lib,name,returns,*args):
            fun=getattr(lib,name)
            fun.argtypes,fun.restype=args,returns
            return fun
        config=bind(base,'cmd_ln_parse_r',pointer,pointer,pointer,C.c_int,C.POINTER(C.c_char_p),C.c_int)
        ps_args=bind(ps,'ps_args',pointer)
        argv=['phase8','-hmm',str(MODEL/'en-us'),'-lm',str(MODEL/'en-us.lm.bin'),
              '-dict',str(MODEL/'cmudict-en-us.dict'),'-samprate','16000','-logfn','/dev/null']
        # cmd_ln retains the argument storage for the lifetime of the decoder.
        self.argv=(C.c_char_p*len(argv))(*(v.encode() for v in argv))
        cfg=config(None,ps_args(),len(argv),self.argv,1)
        self.decoder=bind(ps,'ps_init',pointer,pointer)(cfg) if cfg else None
        if not self.decoder:
            raise RuntimeError('PocketSphinx legacy decoder initialization failed')
        self.start=bind(ps,'ps_start_utt',C.c_int,pointer)
        self.process=bind(ps,'ps_process_raw',C.c_int,pointer,C.POINTER(C.c_int16),C.c_size_t,C.c_int,C.c_int)
        self.end=bind(ps,'ps_end_utt',C.c_int,pointer)
        self.hyp=bind(ps,'ps_get_hyp',C.c_char_p,pointer,C.POINTER(C.c_int32))
        self.prob=bind(ps,'ps_get_prob',C.c_int32,pointer)
        self.logmath=bind(ps,'ps_get_logmath',pointer,pointer)(self.decoder)
        self.exp=bind(base,'logmath_exp',C.c_double,pointer,C.c_int)
        self.free=bind(ps,'ps_free',C.c_int,pointer)

    def decode(self,path):
        data=pcm(path)
        count=len(data)//2
        raw=(C.c_int16*count).from_buffer_copy(data)
        decoder=self.decoder
        if self.start(decoder)<0:
            raise RuntimeError('Could not start recognition')
        processed=self.process(decoder,raw,count,0,1)
        ended=self.end(decoder)
        if processed<0 or ended<0:
            raise RuntimeError('Could not finish recognition')
        text=self.hyp(decoder,None)
        return (text.decode() if text else '',self.exp(self.logmath,self.prob(decoder)) if text else 0.)

    def close(self):
        self.free(self.decoder)


def pcm(path):
    with wave.open(str(path),'rb') as source:
        if (source.getnchannels(),source.getsampwidth(),source.getframerate())!=(1,2,16000):
            raise ValueError('Expected mono 16 kHz signed PCM16 WAV')
        count=source.getnframes()
        if not 1600<=count<=80000:
            raise ValueError('Audio window must be 0.1–5 seconds')
        data=source.readframes(count)
        if len(data)!=2*count:
            raise ValueError('Truncated waveform')
        return data


COMMANDS=['hello','stop','be quiet','sing a song','thank you','repeat']


def vosk_decoder(library,model_path):
    lib=C.CDLL(str(library))
    ptr=C.c_void_p
    def bind(name,returns,*args):
        fn=getattr(lib,'vosk_'+name)
        fn.argtypes,fn.restype=args,returns
        return fn
    bind('set_log_level',None,C.c_int)(-1)
    model=bind('model_new',ptr,C.c_char_p)(str(model_path).encode())
    if not model:
        raise RuntimeError('Could not load Vosk acoustic model')
    create=bind('recognizer_new_grm',ptr,ptr,C.c_float,C.c_char_p)
    accept=bind('recognizer_accept_waveform',C.c_int,ptr,C.c_char_p,C.c_int)
    result=bind('recognizer_final_result',C.c_char_p,ptr)
    words=bind('recognizer_set_words',None,ptr,C.c_int)
    free=bind('recognizer_free',None,ptr)
    grammar=json.dumps(COMMANDS+['[unk]']).encode()
    def run(path):
        raw=pcm(path)
        rec=create(model,16000.,grammar)
        if not rec:
            raise RuntimeError('Vosk grammar initialization failed')
        try:
            words(rec,1)
            if accept(rec,raw,len(raw))<0:
                raise RuntimeError('Vosk decode failed')
            decoded=json.loads(result(rec))
            return decoded.get('text',''),min((r['conf'] for r in decoded.get('result',[])),default=0.)
        finally:
            free(rec)
    return run,lambda:bind('model_free',None,ptr)(model)



class VoskDecoder:
    def __init__(self,root):
        root=Path(root)
        self.decode,self.close=vosk_decoder(root/'libvosk.so',root/'vosk-model-small-en-us-0.15')
