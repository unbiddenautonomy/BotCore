# One thing a person said or typed, as the voice pipeline or the phone page heard it.
# Published on /hmi/heard; language to goal reads it. The stop word never comes here.

builtin_interfaces/Time stamp
string text         # As recognised: Roman or Devanagari script, not cleaned up.
float32 confidence  # 0..1 from the recogniser; 1.0 for typed text.
string lang         # en, hi or hinglish; empty when unknown.
string source       # mic, file, text or phone.
string engine       # The recogniser, such as vosk or whisper. For logs only.
