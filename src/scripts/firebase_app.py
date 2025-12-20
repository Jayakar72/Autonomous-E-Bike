from flask import Flask, request
from subprocess import call

app = Flask(__name__)

@app.route('/firebase_flask', methods=['GET', 'POST'])
def firebase_flask():
    # Your Python script execution code goes here
    call(["python", "f2_fetch.py"])
    return "Python script triggered successfully"

if __name__ == '__main__':
    app.run(host='192.168.21.210', port=5008)