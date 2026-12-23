import os
import time
import rclpy
import threading
from pathlib import Path
from rclpy.node import Node
from std_srvs.srv import Trigger, Empty
from std_msgs.msg import String, Bool

from speech import speech
from large_models.config import *

class TTSNode(Node):
    
    def __init__(self, name):
        
        rclpy.init()
        super().__init__(name, namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.declare_parameter('offline', 'false')
        self.text = None
        speech.set_volume(80)

        self.offline = False
        self.language = os.environ["ASR_LANGUAGE"]
        if self.offline:
            model_path = f'{sherpa_onnx_path}/{offline_tts}'
            if self.language == 'Chinese':
                self.tts = speech.OfflineRealTimeTTS(
                    provider="cuda",
                    debug=1,
                    matcha_acoustic_model=os.path.join(model_path, 'model-steps-3.onnx'),
                    matcha_vocoder=os.path.join(sherpa_onnx_path, 'vocos-22khz-univ.onnx'),
                    matcha_lexicon=os.path.join(model_path, 'lexicon.txt'),
                    matcha_tokens=os.path.join(model_path, 'tokens.txt'),
                    tts_rule_fsts=f'{model_path}/phone.fst,{model_path}/date.fst,{model_path}/number.fst',
                    log=self.get_logger(),
                    sherpa = self.sherpa_onnx
                )
            else:
                self.tts = speech.OfflineRealTimeTTS(
                    provider="cuda",
                    debug=1,
                    vits_model=os.path.join(model_path, f'{offline_tts}.onnx'),
                    vits_lexicon=os.path.join(model_path, 'lexicon.txt'),
                    vits_tokens=os.path.join(model_path, 'tokens.txt'),
                    log=self.get_logger(),
                    sherpa = self.sherpa_onnx
                )
        else:
            if self.language == 'Chinese':
                self.tts = speech.RealTimeTTS(log=self.get_logger())
            else:
                self.tts = speech.RealTimeOpenAITTS(log=self.get_logger())

        self.play_finish_pub = self.create_publisher(Bool, '~/play_finish', 1)
        self.create_subscription(String, '~/tts_text', self.tts_callback, 1)

        threading.Thread(target=self.tts_process, daemon=True).start()
        self.create_service(Empty, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        
        return response

    def tts_callback(self, msg):
        
        self.text = msg.data

    def tts_process(self):
        
        while True:
            if self.text is not None:
                if self.text == '':
                    speech.play_audio(no_voice_audio_path)
                else:
                    if self.offline:
                        self.tts.tts(self.text, sid=offline_tts_speaker)
                    else:
                        self.tts.tts(self.text, model=tts_model, voice=voice_model)
                self.text = None
                msg = Bool()
                msg.data = True
                self.play_finish_pub.publish(msg)
            else:
                time.sleep(0.01)

def main():
    node = TTSNode('tts_node')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('shutdown')
    finally:
        rclpy.shutdown() 

if __name__ == "__main__":
    main()
